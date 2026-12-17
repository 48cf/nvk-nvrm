/*
 * Copyright © 2026
 * SPDX-License-Identifier: MIT
 */

#include "nvkmd_nvrm.h"

#include "vk_log.h"

#undef Status /* Xlib */

#include "nvtypes.h"
#include "nvos.h"
#include "nvstatus.h"
#include "class/cl50a0.h"
#include "class/cl90f1.h"
#include "ctrl/ctrl2080/ctrl2080tmr.h"

#define NVKMD_NVRM_OWNER 0x4e564b31 /* 'NVK1' */

uint32_t
nvkmd_nvrm_dev_reserve_va(struct nvkmd_nvrm_dev *dev,
                          uint64_t start, uint64_t end,
                          bool sparse, nvrm_handle *h_out)
{
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(dev->base.pdev);

   /* LAZY: don't reserve page tables for the whole range up front.
    * SPARSE: unmapped pages read zero instead of faulting.  RM drops LAZY
    * for sparse reservations, so those should stay small.
    */
   NV_MEMORY_ALLOCATION_PARAMS params = {
      .owner = NVKMD_NVRM_OWNER,
      .type = NVOS32_TYPE_IMAGE,
      .flags = NVOS32_ALLOC_FLAGS_VIRTUAL |
               NVOS32_ALLOC_FLAGS_FIXED_ADDRESS_ALLOCATE |
               (sparse ? NVOS32_ALLOC_FLAGS_SPARSE : NVOS32_ALLOC_FLAGS_LAZY),
      .attr = DRF_DEF(OS32, _ATTR, _PAGE_SIZE, _DEFAULT),
      .offset = start,
      .size = end - start,
      .hVASpace = dev->h_vaspace,
   };

   *h_out = nvkmd_nvrm_alloc_handle(pdev);
   uint32_t st = nvkmd_nvrm_alloc(pdev->ctl_fd, pdev->h_client,
                                  pdev->h_device, h_out,
                                  NV50_MEMORY_VIRTUAL,
                                  &params, sizeof(params));
   if (st != NV_OK)
      *h_out = 0;

   return st;
}

nvrm_handle
nvkmd_nvrm_dev_virt_for_addr(struct nvkmd_nvrm_dev *dev, uint64_t addr)
{
   assert(addr >= NVKMD_NVRM_HEAP_START && addr < NVKMD_NVRM_VA_END);
   assert(addr < NVKMD_NVRM_GSP_HOLE_START ||
          addr >= NVKMD_NVRM_GSP_HOLE_END);
   assert(addr < NVKMD_NVRM_SPARSE_START ||
          addr >= NVKMD_NVRM_SPARSE_END);

   if (addr < NVKMD_NVRM_GSP_HOLE_START)
      return dev->h_virt_lo;
   else if (addr < NVKMD_NVRM_SPARSE_START)
      return dev->h_virt_mid;
   else
      return dev->h_virt_replay;
}

static void
nvrm_dev_free_objects(struct nvkmd_nvrm_dev *dev)
{
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(dev->base.pdev);

   if (dev->h_virt_replay)
      nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client,
                      pdev->h_device, dev->h_virt_replay);
   if (dev->h_virt_mid)
      nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client,
                      pdev->h_device, dev->h_virt_mid);
   if (dev->h_virt_lo)
      nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client,
                      pdev->h_device, dev->h_virt_lo);
   if (dev->h_vaspace)
      nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client,
                      pdev->h_device, dev->h_vaspace);
}

VkResult
nvkmd_nvrm_create_dev(struct nvkmd_pdev *_pdev,
                      struct vk_object_base *log_obj,
                      struct nvkmd_dev **dev_out)
{
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(_pdev);
   VkResult result;
   uint32_t st;

   struct nvkmd_nvrm_dev *dev = CALLOC_STRUCT(nvkmd_nvrm_dev);
   if (dev == NULL)
      return vk_error(log_obj, VK_ERROR_OUT_OF_HOST_MEMORY);

   dev->base.ops = &nvkmd_nvrm_dev_ops;
   dev->base.pdev = &pdev->base;
   dev->base.va_start = 0;
   dev->base.va_end = NVKMD_NVRM_VA_END;

   list_inithead(&dev->base.mems);
   simple_mtx_init(&dev->base.mems_mutex, mtx_plain);

   /* One VA space per VkDevice, like nouveau's per-fd VM */
   NV_VASPACE_ALLOCATION_PARAMETERS vas = {
      .index = NV_VASPACE_ALLOCATION_INDEX_GPU_NEW,
      .flags = NV_VASPACE_ALLOCATION_FLAGS_RETRY_PTE_ALLOC_IN_SYS,
   };
   dev->h_vaspace = nvkmd_nvrm_alloc_handle(pdev);
   st = nvkmd_nvrm_alloc(pdev->ctl_fd, pdev->h_client, pdev->h_device,
                         &dev->h_vaspace, FERMI_VASPACE_A,
                         &vas, sizeof(vas));
   if (st != NV_OK) {
      dev->h_vaspace = 0;
      result = vk_errorf(log_obj, VK_ERROR_INITIALIZATION_FAILED,
                         "nvrm: alloc FERMI_VASPACE_A failed: %s",
                         nvkmd_nvrm_status_str(st));
      goto fail;
   }

   st = nvkmd_nvrm_dev_reserve_va(dev, NVKMD_NVRM_HEAP_START,
                                  NVKMD_NVRM_GSP_HOLE_START, false,
                                  &dev->h_virt_lo);
   if (st == NV_OK)
      st = nvkmd_nvrm_dev_reserve_va(dev, NVKMD_NVRM_GSP_HOLE_END,
                                     NVKMD_NVRM_SPARSE_START, false,
                                     &dev->h_virt_mid);
   if (st == NV_OK)
      st = nvkmd_nvrm_dev_reserve_va(dev, NVKMD_NVRM_REPLAY_HEAP_START,
                                     NVKMD_NVRM_VA_END, false,
                                     &dev->h_virt_replay);
   if (st != NV_OK) {
      result = vk_errorf(log_obj, VK_ERROR_INITIALIZATION_FAILED,
                         "nvrm: reserving GPU VA failed: %s",
                         nvkmd_nvrm_status_str(st));
      goto fail;
   }

   simple_mtx_init(&dev->heap_mutex, mtx_plain);

   util_vma_heap_init(&dev->heap, NVKMD_NVRM_HEAP_START,
                      NVKMD_NVRM_SPARSE_START - NVKMD_NVRM_HEAP_START);
   util_vma_heap_init(&dev->sparse_heap, NVKMD_NVRM_SPARSE_START,
                      NVKMD_NVRM_SPARSE_END - NVKMD_NVRM_SPARSE_START);
   /* Keep allocations out of the GSP-RM hole */
   ASSERTED bool hole_ok =
      util_vma_heap_alloc_addr(&dev->heap, NVKMD_NVRM_GSP_HOLE_START,
                               NVKMD_NVRM_GSP_HOLE_END -
                               NVKMD_NVRM_GSP_HOLE_START);
   assert(hole_ok);

   util_vma_heap_init(&dev->replay_heap, NVKMD_NVRM_REPLAY_HEAP_START,
                      NVKMD_NVRM_REPLAY_HEAP_END -
                      NVKMD_NVRM_REPLAY_HEAP_START);

   *dev_out = &dev->base;

   return VK_SUCCESS;

fail:
   nvrm_dev_free_objects(dev);
   simple_mtx_destroy(&dev->base.mems_mutex);
   FREE(dev);
   return result;
}

static void
nvkmd_nvrm_dev_destroy(struct nvkmd_dev *_dev)
{
   struct nvkmd_nvrm_dev *dev = nvkmd_nvrm_dev(_dev);

   util_vma_heap_finish(&dev->heap);
   util_vma_heap_finish(&dev->sparse_heap);
   util_vma_heap_finish(&dev->replay_heap);
   simple_mtx_destroy(&dev->heap_mutex);

   nvrm_dev_free_objects(dev);
   simple_mtx_destroy(&dev->base.mems_mutex);
   FREE(dev);
}

static uint64_t
nvkmd_nvrm_dev_get_gpu_timestamp(struct nvkmd_dev *dev)
{
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(dev->pdev);

   NV2080_CTRL_TIMER_GET_TIME_PARAMS params = { 0 };
   if (nvkmd_nvrm_control(pdev->ctl_fd, pdev->h_client, pdev->h_subdevice,
                          NV2080_CTRL_CMD_TIMER_GET_TIME,
                          &params, sizeof(params)) != NV_OK)
      return 0;

   return params.time_nsec;
}

static int
nvkmd_nvrm_dev_get_drm_fd(struct nvkmd_dev *dev)
{
   /* Used by the Vulkan runtime for syncobjs */
   return nvkmd_nvrm_pdev(dev->pdev)->render_fd;
}

const struct nvkmd_dev_ops nvkmd_nvrm_dev_ops = {
   .destroy = nvkmd_nvrm_dev_destroy,
   .get_gpu_timestamp = nvkmd_nvrm_dev_get_gpu_timestamp,
   .get_drm_fd = nvkmd_nvrm_dev_get_drm_fd,
   .alloc_mem = nvkmd_nvrm_alloc_mem,
   .alloc_tiled_mem = nvkmd_nvrm_alloc_tiled_mem,
   .import_dma_buf = nvkmd_nvrm_import_dma_buf,
   .alloc_va = nvkmd_nvrm_alloc_va,
   .create_ctx = nvkmd_nvrm_create_ctx,
};
