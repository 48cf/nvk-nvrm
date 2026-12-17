/*
 * Copyright © 2026
 * SPDX-License-Identifier: MIT
 */

#include "nvkmd_nvrm.h"

#include "util/bitscan.h"
#include "util/u_math.h"
#include "vk_log.h"

#include <fcntl.h>
#include <inttypes.h>
#include <stdio.h>
#include <sys/mman.h>
#include <unistd.h>

#undef Status /* Xlib */

#include "nvtypes.h"
#include "nvos.h"
#include "nvstatus.h"
#include "nv_escape.h"
#include "nv-unix-nvos-params-wrappers.h"
#include "class/cl003e.h"
#include "class/cl0040.h"

#define NVKMD_NVRM_OWNER 0x4e564b31 /* 'NVK1' */
#define NVKMD_NVRM_VRAM_PAGE_B (64 * 1024)
#define NVKMD_NVRM_SYSMEM_PAGE_B 4096

static uint32_t
nvrm_alloc_phys(struct nvkmd_nvrm_pdev *pdev, bool vram, uint64_t size_B,
                nvrm_handle *h_out)
{
   NV_MEMORY_ALLOCATION_PARAMS params = {
      .owner = NVKMD_NVRM_OWNER,
      .type = NVOS32_TYPE_IMAGE,
      .size = size_B,
   };

   uint32_t cls;
   if (vram) {
      cls = NV01_MEMORY_LOCAL_USER;
      /* PHYSICALITY_DEFAULT would mean contiguous */
      params.attr = DRF_DEF(OS32, _ATTR, _LOCATION, _VIDMEM) |
                    DRF_DEF(OS32, _ATTR, _PHYSICALITY, _NONCONTIGUOUS) |
                    DRF_DEF(OS32, _ATTR, _PAGE_SIZE, _BIG) |
                    DRF_DEF(OS32, _ATTR, _FORMAT, _PITCH);
   } else {
      cls = NV01_MEMORY_SYSTEM;
      /* CPU-cached; GPU coherence comes from CACHE_SNOOP at map time */
      params.attr = DRF_DEF(OS32, _ATTR, _LOCATION, _PCI) |
                    DRF_DEF(OS32, _ATTR, _PHYSICALITY, _NONCONTIGUOUS) |
                    DRF_DEF(OS32, _ATTR, _COHERENCY, _CACHED) |
                    DRF_DEF(OS32, _ATTR, _PAGE_SIZE, _4KB);
      params.attr2 = DRF_DEF(OS32, _ATTR2, _GPU_CACHEABLE, _NO);
   }

   *h_out = nvkmd_nvrm_alloc_handle(pdev);
   uint32_t st = nvkmd_nvrm_alloc(pdev->ctl_fd, pdev->h_client,
                                  pdev->h_device, h_out, cls,
                                  &params, sizeof(params));
   if (st != NV_OK)
      *h_out = 0;

   return st;
}

static VkResult
nvrm_alloc_mem(struct nvkmd_dev *_dev, struct vk_object_base *log_obj,
               uint64_t size_B, uint64_t align_B, uint8_t pte_kind,
               enum nvkmd_mem_flags flags, struct nvkmd_mem **mem_out)
{
   struct nvkmd_nvrm_dev *dev = nvkmd_nvrm_dev(_dev);
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(_dev->pdev);
   VkResult result;
   uint32_t st;

   assert(util_bitcount(flags & NVKMD_MEM_PLACEMENT_FLAGS) == 1);

   /* TODO: NVKMD_MEM_SHARED needs dma-buf export */
   if (flags & NVKMD_MEM_SHARED) {
      return vk_errorf(log_obj, VK_ERROR_FEATURE_NOT_PRESENT,
                       "nvrm: shared memory is not implemented yet");
   }

   bool vram = !(flags & NVKMD_MEM_GART) &&
               pdev->base.dev_info.vram_size_B > 0;

   /* CPU maps of VRAM go through BAR1, and RM keeps them pinned for the
    * mapping's lifetime.  Without resizable BAR that's only 256 MiB shared
    * by every process, so mappable LOCAL memory (NVK's internal heaps,
    * pushbufs, ...) goes to sysmem instead.  Explicit VRAM requests (the
    * host-visible VRAM memory type) still get VRAM.
    */
   if (vram && (flags & NVKMD_MEM_LOCAL) && (flags & NVKMD_MEM_CAN_MAP) &&
       pdev->base.dev_info.bar_size_B < pdev->base.dev_info.vram_size_B)
      vram = false;

   /* Discrete GPU: sysmem maps are cached+snooped, VRAM maps are WC.  Both
    * are coherent from Vulkan's point of view.
    */
   flags |= NVKMD_MEM_COHERENT;

   align_B = MAX2(align_B, pdev->base.bind_align_B);
   size_B = align64(size_B, align_B);

   nvrm_handle h_mem;
   st = nvrm_alloc_phys(pdev, vram, size_B, &h_mem);
   if (st != NV_OK && vram && (flags & NVKMD_MEM_LOCAL)) {
      /* LOCAL may spill to GART when VRAM is full */
      vram = false;
      st = nvrm_alloc_phys(pdev, vram, size_B, &h_mem);
   }
   if (st != NV_OK) {
      return vk_errorf(log_obj, VK_ERROR_OUT_OF_DEVICE_MEMORY,
                       "nvrm: allocating %" PRIu64 " B of %s failed: %s",
                       size_B, vram ? "VRAM" : "sysmem",
                       nvkmd_nvrm_status_str(st));
   }

   struct nvkmd_nvrm_mem *mem = CALLOC_STRUCT(nvkmd_nvrm_mem);
   if (mem == NULL) {
      result = vk_error(log_obj, VK_ERROR_OUT_OF_HOST_MEMORY);
      goto fail_phys;
   }

   nvkmd_mem_init(&dev->base, &mem->base, &nvkmd_nvrm_mem_ops,
                  flags, size_B, pdev->base.bind_align_B);
   mem->h_mem = h_mem;
   mem->is_vram = vram;

   result = nvkmd_dev_alloc_va(&dev->base, log_obj,
                               vram ? 0 : NVKMD_VA_GART, pte_kind,
                               size_B, align_B, 0 /* fixed_addr */,
                               &mem->base.va);
   if (result != VK_SUCCESS)
      goto fail_mem;

   result = nvkmd_va_bind_mem(mem->base.va, log_obj, 0 /* va_offset_B */,
                              &mem->base, 0 /* mem_offset_B */, size_B);
   if (result != VK_SUCCESS)
      goto fail_va;

   *mem_out = &mem->base;

   return VK_SUCCESS;

fail_va:
   nvkmd_va_free(mem->base.va);
fail_mem:
   FREE(mem);
fail_phys:
   nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client, pdev->h_device, h_mem);
   return result;
}

VkResult
nvkmd_nvrm_alloc_mem(struct nvkmd_dev *dev, struct vk_object_base *log_obj,
                     uint64_t size_B, uint64_t align_B,
                     enum nvkmd_mem_flags flags,
                     struct nvkmd_mem **mem_out)
{
   return nvrm_alloc_mem(dev, log_obj, size_B, align_B, 0 /* pte_kind */,
                         flags, mem_out);
}

VkResult
nvkmd_nvrm_alloc_tiled_mem(struct nvkmd_dev *dev,
                           struct vk_object_base *log_obj,
                           uint64_t size_B, uint64_t align_B,
                           uint8_t pte_kind, uint16_t tile_mode,
                           enum nvkmd_mem_flags flags,
                           struct nvkmd_mem **mem_out)
{
   /* tile_mode only matters to the kernel for scanout/sharing */
   return nvrm_alloc_mem(dev, log_obj, size_B, align_B, pte_kind,
                         flags, mem_out);
}

VkResult
nvkmd_nvrm_import_dma_buf(struct nvkmd_dev *dev,
                          struct vk_object_base *log_obj,
                          int fd, uint64_t va_align_B,
                          struct nvkmd_mem **mem_out)
{
   return vk_errorf(log_obj, VK_ERROR_INVALID_EXTERNAL_HANDLE,
                    "nvrm: dma-buf import is not implemented yet");
}

static void
nvkmd_nvrm_mem_free(struct nvkmd_mem *_mem)
{
   struct nvkmd_nvrm_mem *mem = nvkmd_nvrm_mem(_mem);
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(_mem->dev->pdev);

   nvkmd_va_free(mem->base.va);
   nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client, pdev->h_device, mem->h_mem);
   FREE(mem);
}

static uint64_t
nvrm_map_size(const struct nvkmd_nvrm_mem *mem)
{
   /* NVK sub-allocates from the whole (padded) size_B, so map all of it.
    * minPlacedMemoryMapAlignment tells apps about the padding.
    */
   return align64(mem->base.size_B, NVKMD_NVRM_SYSMEM_PAGE_B);
}

/* CPU mapping:  RM wants a dedicated fd per mapping (ctl for sysmem, the
 * GPU node for VRAM/BAR1), which gets bound to the mapping by
 * NV_ESC_RM_MAP_MEMORY and then mmap()ed at offset 0.
 */
static VkResult
nvkmd_nvrm_mem_map(struct nvkmd_mem *_mem,
                   struct vk_object_base *log_obj,
                   enum nvkmd_mem_map_flags map_flags,
                   void *fixed_addr,
                   void **map_out)
{
   struct nvkmd_nvrm_mem *mem = nvkmd_nvrm_mem(_mem);
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(_mem->dev->pdev);

   char path[32];
   if (mem->is_vram)
      snprintf(path, sizeof(path), "/dev/nvidia%u", pdev->minor);
   else
      snprintf(path, sizeof(path), "/dev/nvidiactl");

   int map_fd = open(path, O_RDWR | O_CLOEXEC);
   if (map_fd < 0) {
      return vk_errorf(log_obj, VK_ERROR_MEMORY_MAP_FAILED,
                       "nvrm: failed to open %s: %m", path);
   }

   nv_ioctl_nvos33_parameters_with_fd p = {
      .params = {
         .hClient = pdev->h_client,
         .hDevice = pdev->h_device,
         .hMemory = mem->h_mem,
         .offset = 0,
         .length = nvrm_map_size(mem),
         .flags = DRF_DEF(OS33, _FLAGS, _ACCESS, _READ_WRITE),
      },
      .fd = map_fd,
   };

   if (nvkmd_nvrm_ioctl(pdev->ctl_fd, NV_ESC_RM_MAP_MEMORY, &p, sizeof(p)))
      p.params.status = NV_ERR_GENERIC;
   if (p.params.status != NV_OK) {
      close(map_fd);
      return vk_errorf(log_obj, VK_ERROR_MEMORY_MAP_FAILED,
                       "nvrm: RM_MAP_MEMORY failed: %s",
                       nvkmd_nvrm_status_str(p.params.status));
   }

   int prot = 0;
   if (map_flags & NVKMD_MEM_MAP_RD)
      prot |= PROT_READ;
   if (map_flags & NVKMD_MEM_MAP_WR)
      prot |= PROT_WRITE;

   int mmap_flags = MAP_SHARED;
   if (map_flags & NVKMD_MEM_MAP_FIXED)
      mmap_flags |= MAP_FIXED;

   void *map = mmap(fixed_addr, nvrm_map_size(mem), prot, mmap_flags,
                    map_fd, 0);
   /* The mapping holds its own reference to the file */
   close(map_fd);

   const uint64_t cookie = (uint64_t)(uintptr_t)p.params.pLinearAddress;

   if (map == MAP_FAILED) {
      NVOS34_PARAMETERS u = {
         .hClient = pdev->h_client,
         .hDevice = pdev->h_device,
         .hMemory = mem->h_mem,
         .pLinearAddress = (NvP64)(uintptr_t)cookie,
      };
      nvkmd_nvrm_ioctl(pdev->ctl_fd, NV_ESC_RM_UNMAP_MEMORY, &u, sizeof(u));
      return vk_errorf(log_obj, VK_ERROR_MEMORY_MAP_FAILED,
                       "nvrm: mmap failed: %m");
   }

   if (map_flags & NVKMD_MEM_MAP_CLIENT)
      mem->client_map_cookie = cookie;
   else
      mem->map_cookie = cookie;

   *map_out = map;

   return VK_SUCCESS;
}

static void
nvkmd_nvrm_mem_unmap(struct nvkmd_mem *_mem,
                     enum nvkmd_mem_map_flags flags,
                     void *map)
{
   struct nvkmd_nvrm_mem *mem = nvkmd_nvrm_mem(_mem);
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(_mem->dev->pdev);

   /* munmap first: RM's unmap releases the BAR1 window */
   munmap(map, nvrm_map_size(mem));

   uint64_t *cookie = (flags & NVKMD_MEM_MAP_CLIENT) ?
                      &mem->client_map_cookie : &mem->map_cookie;

   NVOS34_PARAMETERS u = {
      .hClient = pdev->h_client,
      .hDevice = pdev->h_device,
      .hMemory = mem->h_mem,
      .pLinearAddress = (NvP64)(uintptr_t)*cookie,
   };
   nvkmd_nvrm_ioctl(pdev->ctl_fd, NV_ESC_RM_UNMAP_MEMORY, &u, sizeof(u));
   *cookie = 0;
}

/* Replaces a (client) mapping with an inaccessible anonymous one, keeping
 * the address range reserved (VK_EXT_map_memory_placed).
 */
static VkResult
nvkmd_nvrm_mem_overmap(struct nvkmd_mem *_mem,
                       struct vk_object_base *log_obj,
                       enum nvkmd_mem_map_flags flags,
                       void *map)
{
   struct nvkmd_nvrm_mem *mem = nvkmd_nvrm_mem(_mem);
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(_mem->dev->pdev);

   void *new_map = mmap(map, nvrm_map_size(mem), PROT_NONE,
                        MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
   if (new_map == MAP_FAILED) {
      return vk_errorf(log_obj, VK_ERROR_MEMORY_MAP_FAILED,
                       "Failed to map over original mapping");
   }
   assert(new_map == map);

   /* The CPU mapping is gone; release RM's side of it too */
   uint64_t *cookie = (flags & NVKMD_MEM_MAP_CLIENT) ?
                      &mem->client_map_cookie : &mem->map_cookie;
   NVOS34_PARAMETERS u = {
      .hClient = pdev->h_client,
      .hDevice = pdev->h_device,
      .hMemory = mem->h_mem,
      .pLinearAddress = (NvP64)(uintptr_t)*cookie,
   };
   nvkmd_nvrm_ioctl(pdev->ctl_fd, NV_ESC_RM_UNMAP_MEMORY, &u, sizeof(u));
   *cookie = 0;

   return VK_SUCCESS;
}

static VkResult
nvkmd_nvrm_mem_export_dma_buf(struct nvkmd_mem *mem,
                              struct vk_object_base *log_obj,
                              int *fd_out)
{
   return vk_errorf(log_obj, VK_ERROR_FEATURE_NOT_PRESENT,
                    "nvrm: dma-buf export is not implemented yet");
}

static uint32_t
nvkmd_nvrm_mem_log_handle(struct nvkmd_mem *mem)
{
   return nvkmd_nvrm_mem(mem)->h_mem;
}

const struct nvkmd_mem_ops nvkmd_nvrm_mem_ops = {
   .free = nvkmd_nvrm_mem_free,
   .map = nvkmd_nvrm_mem_map,
   .unmap = nvkmd_nvrm_mem_unmap,
   .overmap = nvkmd_nvrm_mem_overmap,
   .export_dma_buf = nvkmd_nvrm_mem_export_dma_buf,
   .log_handle = nvkmd_nvrm_mem_log_handle,
};
