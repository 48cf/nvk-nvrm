/*
 * Copyright © 2026
 * SPDX-License-Identifier: MIT
 */

#include "nvkmd_nvrm.h"

#include "util/bitscan.h"
#include "vk_log.h"

#include <inttypes.h>

#undef Status /* Xlib */

#include "nvtypes.h"
#include "nvos.h"
#include "nvstatus.h"
#include "nv_escape.h"

static VkResult MUST_CHECK
alloc_heap_addr_locked(struct nvkmd_nvrm_dev *dev,
                       struct vk_object_base *log_obj,
                       enum nvkmd_va_flags flags,
                       uint64_t size_B, uint64_t align_B,
                       uint64_t fixed_addr, uint64_t *addr_out)
{
   if (flags & NVKMD_VA_ALLOC_FIXED) {
      assert(flags & NVKMD_VA_REPLAY);

      if (fixed_addr < NVKMD_NVRM_REPLAY_HEAP_START ||
          fixed_addr >= NVKMD_NVRM_REPLAY_HEAP_END) {
         return vk_errorf(log_obj, VK_ERROR_INVALID_OPAQUE_CAPTURE_ADDRESS,
                          "Capture address 0x%" PRIx64 " not in the replay "
                          "heap address range [0x%" PRIx64 ", 0x%" PRIx64 ")",
                          fixed_addr, NVKMD_NVRM_REPLAY_HEAP_START,
                          NVKMD_NVRM_REPLAY_HEAP_END);
      }

      if (fixed_addr & (align_B - 1)) {
         return vk_errorf(log_obj, VK_ERROR_INVALID_OPAQUE_CAPTURE_ADDRESS,
                          "Unaligned capture address: 0x%" PRIx64, fixed_addr);
      }

      if (!util_vma_heap_alloc_addr(&dev->replay_heap, fixed_addr, size_B)) {
         return vk_errorf(log_obj, VK_ERROR_INVALID_OPAQUE_CAPTURE_ADDRESS,
                          "Replay address collision: 0x%" PRIx64, fixed_addr);
      }

      *addr_out = fixed_addr;
   } else {
      struct util_vma_heap *heap = (flags & NVKMD_VA_REPLAY) ?
                                   &dev->replay_heap : &dev->heap;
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
   simple_mtx_lock(&dev->heap_mutex);
   if (flags & NVKMD_VA_REPLAY)
      util_vma_heap_free(&dev->replay_heap, addr, size_B);
   else
      util_vma_heap_free(&dev->heap, addr, size_B);
   simple_mtx_unlock(&dev->heap_mutex);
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

   /* TODO: sparse needs its own NVOS32_ALLOC_FLAGS_SPARSE reservations,
    * carved out of a range our big lazy reservations don't cover.
    */
   if (flags & NVKMD_VA_SPARSE) {
      return vk_errorf(log_obj, VK_ERROR_FEATURE_NOT_PRESENT,
                       "nvrm: sparse VA is not implemented yet");
   }

   struct nvkmd_nvrm_va *va = CALLOC_STRUCT(nvkmd_nvrm_va);
   if (va == NULL)
      return vk_error(log_obj, VK_ERROR_OUT_OF_HOST_MEMORY);

   const uint32_t min_align_B = _dev->pdev->bind_align_B;
   assert(util_is_power_of_two_or_zero64(align_B));
   align_B = MAX2(align_B, min_align_B);
   size_B = align64(size_B, align_B);

   assert((fixed_addr == 0) == !(flags & NVKMD_VA_ALLOC_FIXED));

   simple_mtx_lock(&dev->heap_mutex);
   result = alloc_heap_addr_locked(dev, log_obj, flags, size_B, align_B,
                                   fixed_addr, &va->base.addr);
   simple_mtx_unlock(&dev->heap_mutex);
   if (result != VK_SUCCESS) {
      FREE(va);
      return result;
   }

   va->base.ops = &nvkmd_nvrm_va_ops;
   va->base.dev = &dev->base;
   va->base.flags = flags;
   va->base.pte_kind = pte_kind;
   va->base.size_B = size_B;

   *va_out = &va->base;

   return VK_SUCCESS;
}

static uint32_t
nvrm_unmap_dma(struct nvkmd_nvrm_dev *dev, uint64_t addr, uint64_t range_B)
{
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(dev->base.pdev);

   /* A non-zero size unmaps (and splits) every mapping overlapping the
    * range, so this works for arbitrary sub-ranges of earlier binds.
    */
   NVOS47_PARAMETERS p = {
      .hClient = pdev->h_client,
      .hDevice = pdev->h_device,
      .hDma = nvkmd_nvrm_dev_virt_for_addr(dev, addr),
      .dmaOffset = addr,
      .size = range_B,
   };

   if (nvkmd_nvrm_ioctl(pdev->ctl_fd, NV_ESC_RM_UNMAP_MEMORY_DMA,
                        &p, sizeof(p)))
      return NV_ERR_GENERIC;

   return p.status;
}

static void
nvkmd_nvrm_va_free(struct nvkmd_va *_va)
{
   struct nvkmd_nvrm_dev *dev = nvkmd_nvrm_dev(_va->dev);
   struct nvkmd_nvrm_va *va = nvkmd_nvrm_va(_va);

   /* Drop whatever is still bound.  RM reports an error if nothing was
    * mapped in the range, which is fine.
    */
   nvrm_unmap_dma(dev, va->base.addr, va->base.size_B);

   free_heap_addr(dev, va->base.flags, va->base.addr, va->base.size_B);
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
      flags |= DRF_DEF(OS46, _FLAGS, _PAGE_SIZE, _BIG);
   } else {
      /* Without this, sysmem PTEs are non-coherent (not snooped) */
      flags |= DRF_DEF(OS46, _FLAGS, _PAGE_SIZE, _4KB) |
               DRF_DEF(OS46, _FLAGS, _CACHE_SNOOP, _ENABLE);
   }
   if (_va->pte_kind != 0)
      flags |= DRF_DEF(OS46, _FLAGS, _PAGE_KIND_OVERRIDE, _YES);

   NVOS46_PARAMETERS p = {
      .hClient = pdev->h_client,
      .hDevice = pdev->h_device,
      .hDma = nvkmd_nvrm_dev_virt_for_addr(dev, addr),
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
      return vk_errorf(log_obj, VK_ERROR_OUT_OF_DEVICE_MEMORY,
                       "nvrm: MAP_MEMORY_DMA of 0x%" PRIx64 " bytes at "
                       "0x%" PRIx64 " failed: %s", range_B, addr,
                       nvkmd_nvrm_status_str(p.status));
   }

   assert(p.dmaOffset == addr);

   return VK_SUCCESS;
}

static VkResult
nvkmd_nvrm_va_unbind(struct nvkmd_va *_va,
                     struct vk_object_base *log_obj,
                     uint64_t va_offset_B,
                     uint64_t range_B)
{
   struct nvkmd_nvrm_dev *dev = nvkmd_nvrm_dev(_va->dev);

   uint32_t st = nvrm_unmap_dma(dev, _va->addr + va_offset_B, range_B);
   if (st != NV_OK) {
      return vk_errorf(log_obj, VK_ERROR_UNKNOWN,
                       "nvrm: UNMAP_MEMORY_DMA failed: %s",
                       nvkmd_nvrm_status_str(st));
   }

   return VK_SUCCESS;
}

const struct nvkmd_va_ops nvkmd_nvrm_va_ops = {
   .free = nvkmd_nvrm_va_free,
   .bind_mem = nvkmd_nvrm_va_bind_mem,
   .unbind = nvkmd_nvrm_va_unbind,
};
