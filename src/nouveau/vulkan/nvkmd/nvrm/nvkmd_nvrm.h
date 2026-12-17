/*
 * Copyright © 2026
 * SPDX-License-Identifier: MIT
 */
#ifndef NVKMD_NVRM_H
#define NVKMD_NVRM_H 1

/* NVKMD backend for NVIDIA's open kernel modules (nvidia.ko from
 * open-gpu-kernel-modules), talking to the resource manager (RM) through
 * /dev/nvidiactl and /dev/nvidiaN.
 *
 * The RM userspace API is not stable: the ioctl structures are tied to the
 * exact driver version (see rm/nvrm_version.h, enforced by the
 * NV_ESC_CHECK_VERSION_STR handshake).
 */

#include "nvkmd/nvkmd.h"
#include "vk_drm_syncobj.h"
#include "util/u_memory.h"
#include "util/vma.h"

#include <stddef.h>
#include <stdint.h>

struct _drmDevice;

/* RM object handle, same as NvHandle */
typedef uint32_t nvrm_handle;

struct nvkmd_nvrm_pdev {
   struct nvkmd_pdev base;

   /* /dev/nvidiactl: all RM_ALLOC/RM_CONTROL/RM_FREE go through this. */
   int ctl_fd;
   /* /dev/nvidiaN: keeps the GPU open and is used for CPU mappings. */
   int dev_fd;
   /* nvidia-drm render node, used for DRM syncobjs. */
   int render_fd;
   int primary_fd;

   uint32_t gpu_id;
   uint32_t minor;

   nvrm_handle h_client;
   nvrm_handle h_device;
   nvrm_handle h_subdevice;

   /* Next free client-local object handle */
   uint32_t next_handle;

   struct vk_sync_type syncobj_sync_type;
   const struct vk_sync_type *sync_types[2];
};

NVKMD_DECL_SUBCLASS(pdev, nvrm);

VkResult nvkmd_nvrm_try_create_pdev(struct _drmDevice *drm_device,
                                    struct vk_object_base *log_obj,
                                    enum nvk_debug debug_flags,
                                    struct nvkmd_pdev **pdev_out);

/* Same VA layout as the nouveau backend: a general heap, a capture/replay
 * heap above it, and nothing above VA_END.  RM never maps below 1 MiB, and
 * GSP-RM pins [4 GiB, 4.5 GiB) in every VA space, so that hole is cut out of
 * the general heap.
 */
#define NVKMD_NVRM_HEAP_START ((uint64_t)1 << 21)
#define NVKMD_NVRM_GSP_HOLE_START ((uint64_t)1 << 32)
#define NVKMD_NVRM_GSP_HOLE_END (NVKMD_NVRM_GSP_HOLE_START + (512ull << 20))
#define NVKMD_NVRM_HEAP_END ((uint64_t)1 << 38)
#define NVKMD_NVRM_REPLAY_HEAP_START NVKMD_NVRM_HEAP_END
#define NVKMD_NVRM_REPLAY_HEAP_END ((uint64_t)1 << 39)
#define NVKMD_NVRM_VA_END NVKMD_NVRM_REPLAY_HEAP_END

struct nvkmd_nvrm_dev {
   struct nvkmd_dev base;

   /* FERMI_VASPACE_A for this device */
   nvrm_handle h_vaspace;
   /* NV50_MEMORY_VIRTUAL objects reserving [HEAP_START, GSP_HOLE_START)
    * and [GSP_HOLE_END, VA_END) in h_vaspace.  All mappings go through one
    * of these.
    */
   nvrm_handle h_virt_lo, h_virt_hi;

   simple_mtx_t heap_mutex;
   struct util_vma_heap heap;
   struct util_vma_heap replay_heap;
};

NVKMD_DECL_SUBCLASS(dev, nvrm);

nvrm_handle nvkmd_nvrm_dev_virt_for_addr(struct nvkmd_nvrm_dev *dev,
                                        uint64_t addr);

VkResult nvkmd_nvrm_create_dev(struct nvkmd_pdev *pdev,
                               struct vk_object_base *log_obj,
                               struct nvkmd_dev **dev_out);

struct nvkmd_nvrm_mem {
   struct nvkmd_mem base;

   /* NV01_MEMORY_LOCAL_USER or NV01_MEMORY_SYSTEM */
   nvrm_handle h_mem;
   bool is_vram;

   /* RM unmap cookies (NVOS33 pLinearAddress) for map and client_map */
   uint64_t map_cookie;
   uint64_t client_map_cookie;
};

NVKMD_DECL_SUBCLASS(mem, nvrm);

VkResult nvkmd_nvrm_alloc_mem(struct nvkmd_dev *dev,
                              struct vk_object_base *log_obj,
                              uint64_t size_B, uint64_t align_B,
                              enum nvkmd_mem_flags flags,
                              struct nvkmd_mem **mem_out);

VkResult nvkmd_nvrm_alloc_tiled_mem(struct nvkmd_dev *dev,
                                    struct vk_object_base *log_obj,
                                    uint64_t size_B, uint64_t align_B,
                                    uint8_t pte_kind, uint16_t tile_mode,
                                    enum nvkmd_mem_flags flags,
                                    struct nvkmd_mem **mem_out);

VkResult nvkmd_nvrm_import_dma_buf(struct nvkmd_dev *dev,
                                   struct vk_object_base *log_obj,
                                   int fd, uint64_t va_align_B,
                                   struct nvkmd_mem **mem_out);

struct nvkmd_nvrm_va {
   struct nvkmd_va base;
};

NVKMD_DECL_SUBCLASS(va, nvrm);

VkResult nvkmd_nvrm_alloc_va(struct nvkmd_dev *dev,
                             struct vk_object_base *log_obj,
                             enum nvkmd_va_flags flags, uint8_t pte_kind,
                             uint64_t size_B, uint64_t align_B,
                             uint64_t fixed_addr, struct nvkmd_va **va_out);

/* Bind contexts are real: RM binds are synchronous ioctls, so we wait for
 * the incoming syncs on the CPU, bind, and signal on the CPU.
 */
struct nvkmd_nvrm_bind_ctx {
   struct nvkmd_ctx base;
};

NVKMD_DECL_SUBCLASS(ctx, nvrm_bind);

/* TODO(milestone 3): real GPFIFO channels.  For now exec contexts accept
 * pushes without running them and signal everything immediately, which is
 * enough to create devices and test memory, but not to run any GPU work.
 */
struct nvkmd_nvrm_exec_ctx {
   struct nvkmd_ctx base;
};

NVKMD_DECL_SUBCLASS(ctx, nvrm_exec);

VkResult nvkmd_nvrm_create_ctx(struct nvkmd_dev *dev,
                               struct vk_object_base *log_obj,
                               enum nvkmd_engines engines,
                               struct nvkmd_ctx **ctx_out);

/*
 * Thin RM API wrappers (nvkmd_nvrm_rm.c).
 *
 * All return an NV_STATUS (NV_OK == 0).  Kernel-level ioctl failures are
 * reported as NV_ERR_GENERIC with errno preserved.
 */

nvrm_handle nvkmd_nvrm_alloc_handle(struct nvkmd_nvrm_pdev *pdev);

uint32_t nvkmd_nvrm_alloc(int ctl_fd, nvrm_handle h_client,
                          nvrm_handle h_parent, nvrm_handle *h_new,
                          uint32_t cls, void *params, uint32_t params_size);

uint32_t nvkmd_nvrm_free(int ctl_fd, nvrm_handle h_client,
                         nvrm_handle h_parent, nvrm_handle h_object);

uint32_t nvkmd_nvrm_control(int ctl_fd, nvrm_handle h_client,
                            nvrm_handle h_object, uint32_t cmd,
                            void *params, uint32_t params_size);

/* Raw nvidia.ko ioctl (NV_ESC_*), returns 0 or -errno. */
int nvkmd_nvrm_ioctl(int fd, uint32_t nr, void *arg, size_t size);

const char *nvkmd_nvrm_status_str(uint32_t status);

#endif /* NVKMD_NVRM_H */
