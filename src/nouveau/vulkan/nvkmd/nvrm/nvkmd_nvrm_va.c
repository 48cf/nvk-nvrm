/*
 * Copyright © 2026
 * SPDX-License-Identifier: MIT
 */

#include "nvkmd_nvrm.h"
#include "util/log.h"

#include "util/bitscan.h"
#include "util/macros.h"
#include "vk_log.h"

#include <inttypes.h>

#undef Status /* Xlib */

#include "nvtypes.h"
#include "nvos.h"
#include "nvstatus.h"
#include "nv_escape.h"

/* Sparse VAs (including capture/replay ones) come from the sparse heap,
 * everything else from the general or replay heap.
 */
static struct util_vma_heap *
heap_for_flags(struct nvkmd_nvrm_dev *dev, enum nvkmd_va_flags flags,
               uint64_t *start_out, uint64_t *end_out)
{
   if (flags & NVKMD_VA_SPARSE) {
      *start_out = NVKMD_NVRM_SPARSE_START;
      *end_out = NVKMD_NVRM_SPARSE_END;
      return &dev->sparse_heap;
   } else if (flags & NVKMD_VA_REPLAY) {
      *start_out = NVKMD_NVRM_REPLAY_HEAP_START;
      *end_out = NVKMD_NVRM_REPLAY_HEAP_END;
      return &dev->replay_heap;
   } else {
      *start_out = NVKMD_NVRM_HEAP_START;
      *end_out = NVKMD_NVRM_SPARSE_START;
      return &dev->heap;
   }
}

static VkResult MUST_CHECK
alloc_heap_addr_locked(struct nvkmd_nvrm_dev *dev,
                       struct vk_object_base *log_obj,
                       enum nvkmd_va_flags flags,
                       uint64_t size_B, uint64_t align_B,
                       uint64_t fixed_addr, uint64_t *addr_out)
{
   uint64_t start, end;
   struct util_vma_heap *heap = heap_for_flags(dev, flags, &start, &end);

   if (flags & NVKMD_VA_ALLOC_FIXED) {
      assert(flags & NVKMD_VA_REPLAY);

      if (fixed_addr < start || fixed_addr >= end) {
         return vk_errorf(log_obj, VK_ERROR_INVALID_OPAQUE_CAPTURE_ADDRESS,
                          "Capture address 0x%" PRIx64 " not in the replay "
                          "heap address range [0x%" PRIx64 ", 0x%" PRIx64 ")",
                          fixed_addr, start, end);
      }

      if (fixed_addr & (align_B - 1)) {
         return vk_errorf(log_obj, VK_ERROR_INVALID_OPAQUE_CAPTURE_ADDRESS,
                          "Unaligned capture address: 0x%" PRIx64, fixed_addr);
      }

      if (!util_vma_heap_alloc_addr(heap, fixed_addr, size_B)) {
         return vk_errorf(log_obj, VK_ERROR_INVALID_OPAQUE_CAPTURE_ADDRESS,
                          "Replay address collision: 0x%" PRIx64, fixed_addr);
      }

      *addr_out = fixed_addr;
   } else {
      *addr_out = util_vma_heap_alloc(heap, size_B, align_B);
      if (*addr_out == 0)
         return vk_errorf(log_obj, VK_ERROR_OUT_OF_DEVICE_MEMORY,
                          "Failed to allocate virtual address range");
   }

   return VK_SUCCESS;
}

static void
free_heap_addr(struct nvkmd_nvrm_dev *dev, enum nvkmd_va_flags flags,
               uint64_t addr, uint64_t size_B)
{
   uint64_t start, end;
   simple_mtx_lock(&dev->heap_mutex);
   util_vma_heap_free(heap_for_flags(dev, flags, &start, &end), addr, size_B);
   simple_mtx_unlock(&dev->heap_mutex);
}

static nvrm_handle
va_virt(struct nvkmd_nvrm_va *va, uint64_t addr)
{
   if (va->h_virt)
      return va->h_virt;

   return nvkmd_nvrm_dev_virt_for_addr(nvkmd_nvrm_dev(va->base.dev), addr);
}

VkResult
nvkmd_nvrm_alloc_va(struct nvkmd_dev *_dev,
                    struct vk_object_base *log_obj,
                    enum nvkmd_va_flags flags, uint8_t pte_kind,
                    uint64_t size_B, uint64_t align_B,
                    uint64_t fixed_addr, struct nvkmd_va **va_out)
{
   struct nvkmd_nvrm_dev *dev = nvkmd_nvrm_dev(_dev);
   VkResult result;

   struct nvkmd_nvrm_va *va = CALLOC_STRUCT(nvkmd_nvrm_va);
   if (va == NULL)
      return vk_error(log_obj, VK_ERROR_OUT_OF_HOST_MEMORY);

   /* Callers bind exactly size_B (rounded to their alignment), so only
    * round the size to that.  The start is always 64K-aligned, though: RM
    * rejects overlapping mappings at the source memory's page size, so two
    * VAs must never share a 64K window.
    */
   const uint32_t min_align_B = _dev->pdev->bind_align_B;
   assert(util_is_power_of_two_or_zero64(align_B));
   align_B = MAX2(align_B, min_align_B);
   if (flags & NVKMD_VA_SPARSE)
      align_B = MAX2(align_B, NVKMD_NVRM_BIG_PAGE_B);
   size_B = align64(size_B, align_B);
   uint64_t addr_align_B = MAX2(align_B, NVKMD_NVRM_BIG_PAGE_B);
   uint64_t heap_size_B = size_B;
   if (flags & NVKMD_VA_SPARSE) {
      addr_align_B = MAX2(addr_align_B, NVKMD_NVRM_SPARSE_ALIGN_B);
      heap_size_B = align64(size_B, NVKMD_NVRM_SPARSE_ALIGN_B);
   }

   assert((fixed_addr == 0) == !(flags & NVKMD_VA_ALLOC_FIXED));

   simple_mtx_lock(&dev->heap_mutex);
   result = alloc_heap_addr_locked(dev, log_obj, flags, heap_size_B,
                                   (flags & NVKMD_VA_ALLOC_FIXED) ?
                                   align_B : addr_align_B,
                                   fixed_addr, &va->base.addr);
   simple_mtx_unlock(&dev->heap_mutex);
   if (result != VK_SUCCESS) {
      FREE(va);
      return result;
   }

   if (flags & NVKMD_VA_SPARSE) {
      uint32_t st = nvkmd_nvrm_dev_reserve_va(dev, va->base.addr,
                                              va->base.addr + heap_size_B,
                                              true, &va->h_virt);
      if (st != NV_OK) {
         free_heap_addr(dev, flags, va->base.addr, heap_size_B);
         FREE(va);
         return vk_errorf(log_obj, VK_ERROR_OUT_OF_DEVICE_MEMORY,
                          "nvrm: sparse VA reservation failed: %s",
                          nvkmd_nvrm_status_str(st));
      }
   }

   va->base.ops = &nvkmd_nvrm_va_ops;
   va->base.dev = &dev->base;
   va->base.flags = flags;
   va->base.pte_kind = pte_kind;
   va->base.size_B = size_B;
   va->heap_size_B = heap_size_B;
   simple_mtx_init(&va->maps_mutex, mtx_plain);
   util_dynarray_init(&va->maps, NULL);

   *va_out = &va->base;

   return VK_SUCCESS;
}

static uint32_t
nvrm_unmap_dma(struct nvkmd_nvrm_va *va, uint64_t addr, uint64_t range_B)
{
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(va->base.dev->pdev);

   /* RM finds the one mapping containing addr and unmaps [addr,
    * addr + range_B) of it, keeping the rest.  The range must not extend
    * past that mapping; see unmap_range_locked().
    */
   NVOS47_PARAMETERS p = {
      .hClient = pdev->h_client,
      .hDevice = pdev->h_device,
      .hDma = va_virt(va, addr),
      .dmaOffset = addr,
      .size = range_B,
   };

   if (nvkmd_nvrm_ioctl(pdev->ctl_fd, NV_ESC_RM_UNMAP_MEMORY_DMA,
                        &p, sizeof(p)))
      return NV_ERR_GENERIC;

   return p.status;
}

struct nvrm_va_map {
   uint64_t start, end;
};

/* Unmap everything in [start, end), one RM call per (part of a) mapping.
 * Called with maps_mutex held.
 */
static void
unmap_range_locked(struct nvkmd_nvrm_va *va, uint64_t start, uint64_t end)
{
   struct util_dynarray keep;
   util_dynarray_init(&keep, NULL);
   util_dynarray_foreach(&va->maps, struct nvrm_va_map, m) {
      if (!(m->start < end && start < m->end)) {
         util_dynarray_append_typed(&keep, struct nvrm_va_map, *m);
         continue;
      }

      const uint64_t u_start = MAX2(m->start, start);
      const uint64_t u_end = MIN2(m->end, end);
      uint32_t st = nvrm_unmap_dma(va, u_start, u_end - u_start);
      if (st != NV_OK) {
         mesa_logw("nvrm: UNMAP_MEMORY_DMA [0x%" PRIx64 ", 0x%" PRIx64
                   ") of mapping [0x%" PRIx64 ", 0x%" PRIx64 ") failed: %s",
                   u_start, u_end, m->start, m->end,
                   nvkmd_nvrm_status_str(st));
      }

      /* RM keeps the parts left and right of the unmapped range */
      if (m->start < u_start) {
         util_dynarray_append_typed(&keep, struct nvrm_va_map,
                                    ((struct nvrm_va_map) { m->start, u_start }));
      }
      if (u_end < m->end) {
         util_dynarray_append_typed(&keep, struct nvrm_va_map,
                                    ((struct nvrm_va_map) { u_end, m->end }));
      }
   }
   util_dynarray_fini(&va->maps);
   va->maps = keep;
}

static void
nvkmd_nvrm_va_free(struct nvkmd_va *_va)
{
   struct nvkmd_nvrm_dev *dev = nvkmd_nvrm_dev(_va->dev);
   struct nvkmd_nvrm_va *va = nvkmd_nvrm_va(_va);

   if (va->h_virt) {
      /* Freeing the reservation drops all mappings in it */
      struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(dev->base.pdev);
      nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client, pdev->h_device,
                      va->h_virt);
   } else {
      /* Drop whatever is still bound */
      simple_mtx_lock(&va->maps_mutex);
      unmap_range_locked(va, va->base.addr, va->base.addr + va->base.size_B);
      simple_mtx_unlock(&va->maps_mutex);
   }

   util_dynarray_fini(&va->maps);
   simple_mtx_destroy(&va->maps_mutex);

   free_heap_addr(dev, va->base.flags, va->base.addr, va->heap_size_B);
   FREE(va);
}

static VkResult
nvkmd_nvrm_va_bind_mem(struct nvkmd_va *_va,
                       struct vk_object_base *log_obj,
                       uint64_t va_offset_B,
                       struct nvkmd_mem *_mem,
                       uint64_t mem_offset_B,
                       uint64_t range_B)
{
   struct nvkmd_nvrm_dev *dev = nvkmd_nvrm_dev(_va->dev);
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(dev->base.pdev);
   struct nvkmd_nvrm_mem *mem = nvkmd_nvrm_mem(_mem);
   const uint64_t addr = _va->addr + va_offset_B;

   assert(_mem->dev == _va->dev);

   uint32_t flags = DRF_DEF(OS46, _FLAGS, _DMA_OFFSET_FIXED, _TRUE) |
                    DRF_DEF(OS46, _FLAGS, _ACCESS, _READ_WRITE);
   if (mem->is_vram) {
      /* VRAM has 64K physical pages; use 64K PTEs when the bind allows */
      const bool big = ((addr | mem_offset_B | range_B) &
                        (NVKMD_NVRM_BIG_PAGE_B - 1)) == 0;
      flags |= big ? DRF_DEF(OS46, _FLAGS, _PAGE_SIZE, _BIG)
                   : DRF_DEF(OS46, _FLAGS, _PAGE_SIZE, _4KB);
   } else {
      /* Without this, sysmem PTEs are non-coherent (not snooped) */
      flags |= DRF_DEF(OS46, _FLAGS, _PAGE_SIZE, _4KB) |
               DRF_DEF(OS46, _FLAGS, _CACHE_SNOOP, _ENABLE);
   }
   if (_va->pte_kind != 0)
      flags |= DRF_DEF(OS46, _FLAGS, _PAGE_KIND_OVERRIDE, _YES);

   struct nvkmd_nvrm_va *va = nvkmd_nvrm_va(_va);
   simple_mtx_lock(&va->maps_mutex);

   /* Binding over a live mapping replaces it (sparse rebinds do this) */
   unmap_range_locked(va, addr, addr + range_B);

   NVOS46_PARAMETERS p = {
      .hClient = pdev->h_client,
      .hDevice = pdev->h_device,
      .hDma = va_virt(nvkmd_nvrm_va(_va), addr),
      .hMemory = mem->h_mem,
      .offset = mem_offset_B,
      .length = range_B,
      .flags = flags,
      .kindOverride = _va->pte_kind,
      .dmaOffset = addr,
   };

   if (nvkmd_nvrm_ioctl(pdev->ctl_fd, NV_ESC_RM_MAP_MEMORY_DMA,
                        &p, sizeof(p)))
      p.status = NV_ERR_GENERIC;

   if (p.status != NV_OK) {
      simple_mtx_unlock(&va->maps_mutex);
      return vk_errorf(log_obj, VK_ERROR_OUT_OF_DEVICE_MEMORY,
                       "nvrm: MAP_MEMORY_DMA of 0x%" PRIx64 " bytes at "
                       "0x%" PRIx64 " failed: %s", range_B, addr,
                       nvkmd_nvrm_status_str(p.status));
   }

   assert(p.dmaOffset == addr);
   util_dynarray_append_typed(&va->maps, struct nvrm_va_map,
                              ((struct nvrm_va_map) { addr, addr + range_B }));
   simple_mtx_unlock(&va->maps_mutex);

   return VK_SUCCESS;
}

static VkResult
nvkmd_nvrm_va_unbind(struct nvkmd_va *_va,
                     struct vk_object_base *log_obj,
                     uint64_t va_offset_B,
                     uint64_t range_B)
{
   /* Unbinding a range with nothing mapped in it is valid in Vulkan (and
    * happens a lot with sparse); we only unmap what's actually there.
    */
   struct nvkmd_nvrm_va *va = nvkmd_nvrm_va(_va);
   const uint64_t start = _va->addr + va_offset_B;
   simple_mtx_lock(&va->maps_mutex);
   unmap_range_locked(va, start, start + range_B);
   simple_mtx_unlock(&va->maps_mutex);

   return VK_SUCCESS;
}

const struct nvkmd_va_ops nvkmd_nvrm_va_ops = {
   .free = nvkmd_nvrm_va_free,
   .bind_mem = nvkmd_nvrm_va_bind_mem,
   .unbind = nvkmd_nvrm_va_unbind,
};
