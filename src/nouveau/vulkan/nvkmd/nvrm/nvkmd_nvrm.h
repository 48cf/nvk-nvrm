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
#include "util/hash_table.h"
#include "util/vma.h"
#include "util/simple_mtx.h"
#include "util/u_dynarray.h"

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

   /* VOLTA_USERMODE_A doorbell page, created on first channel */
   simple_mtx_t usermode_mutex;
   nvrm_handle h_usermode;
   volatile uint32_t *usermode;
   uint64_t usermode_cookie;

   /* GEM handle (on render_fd) -> reference count.  PRIME hands out the
    * same handle every time a dma-buf is imported, including our own
    * exports, so handles are shared between memory objects.
    */
   simple_mtx_t gem_mutex;
   struct hash_table_u64 *gem_refs;

   /* NV2080_CTRL_CMD_FB_GET_SEMAPHORE_SURFACE_LAYOUT */
   bool semsurf_supported;
   bool semsurf_64bit;
   uint64_t semsurf_max_submitted_offset;
};

NVKMD_DECL_SUBCLASS(pdev, nvrm);

void nvkmd_nvrm_pdev_gem_ref(struct nvkmd_nvrm_pdev *pdev, uint32_t handle);
void nvkmd_nvrm_pdev_gem_unref(struct nvkmd_nvrm_pdev *pdev, uint32_t handle);
int nvkmd_nvrm_pdev_gem_prime_import(struct nvkmd_nvrm_pdev *pdev,
                                     int dma_buf_fd, uint32_t *handle_out);

VkResult nvkmd_nvrm_pdev_get_usermode(struct nvkmd_nvrm_pdev *pdev,
                                      struct vk_object_base *log_obj,
                                      volatile uint32_t **usermode_out);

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

/* Sparse VAs each get their own RM sparse reservation, which can't overlap
 * the big lazy ones, so they come from a dedicated slice of the heap.
 */
#define NVKMD_NVRM_SPARSE_START ((uint64_t)1 << 37)
#define NVKMD_NVRM_SPARSE_END NVKMD_NVRM_HEAP_END

/* RM places sparse reservations at PDE (2 MiB) granularity */
#define NVKMD_NVRM_SPARSE_ALIGN_B ((uint64_t)2 << 20)
#define NVKMD_NVRM_BIG_PAGE_B ((uint64_t)64 * 1024)

struct nvkmd_nvrm_dev {
   struct nvkmd_dev base;

   /* FERMI_VASPACE_A for this device */
   nvrm_handle h_vaspace;
   /* Lazy NV50_MEMORY_VIRTUAL objects reserving [HEAP_START,
    * GSP_HOLE_START), [GSP_HOLE_END, SPARSE_START) and [REPLAY_HEAP_START,
    * VA_END) in h_vaspace.  Non-sparse mappings go through one of these.
    */
   nvrm_handle h_virt_lo, h_virt_mid, h_virt_replay;

   simple_mtx_t heap_mutex;
   struct util_vma_heap heap;
   struct util_vma_heap sparse_heap;
   struct util_vma_heap replay_heap;
};

NVKMD_DECL_SUBCLASS(dev, nvrm);

nvrm_handle nvkmd_nvrm_dev_virt_for_addr(struct nvkmd_nvrm_dev *dev,
                                        uint64_t addr);

uint32_t nvkmd_nvrm_dev_reserve_va(struct nvkmd_nvrm_dev *dev,
                                   uint64_t start, uint64_t end,
                                   bool sparse, nvrm_handle *h_out);

VkResult nvkmd_nvrm_create_dev(struct nvkmd_pdev *pdev,
                               struct vk_object_base *log_obj,
                               struct nvkmd_dev **dev_out);

struct nvkmd_nvrm_mem {
   struct nvkmd_mem base;

   /* NV01_MEMORY_LOCAL_USER or NV01_MEMORY_SYSTEM */
   nvrm_handle h_mem;
   bool is_vram;

   /* nvidia-drm GEM handle on render_fd for shared/imported memory */
   uint32_t gem_handle;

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

   /* For sparse VAs, the NV50_MEMORY_VIRTUAL (SPARSE) reserving exactly
    * this VA.  0 otherwise.
    */
   nvrm_handle h_virt;

   /* How much of the heap this VA occupies (size_B, or more for sparse) */
   uint64_t heap_size_B;
   /* RM's UNMAP_MEMORY_DMA only removes (part of) the one mapping
    * containing its start address, so we track every live mapping
    * [start, end) and unmap them one by one.
    */
   simple_mtx_t maps_mutex;
   struct util_dynarray maps;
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

/* Exec contexts are a TSG + subcontext + GPFIFO channel on GR0, with all
 * requested engine classes bound to it.  Every flush appends a host
 * semaphore release of a sequence number; completion is tracked by polling
 * that semaphore.  signal() and sync() wait for completion on the CPU.
 */
#define NVKMD_NVRM_GPFIFO_ENTRIES 1024

struct nvkmd_nvrm_exec_ctx {
   struct nvkmd_ctx base;

   nvrm_handle h_tsg;
   nvrm_handle h_ctxshare;
   nvrm_handle h_channel;

   uint32_t work_submit_token;
   volatile uint32_t *doorbell;

   /* Sysmem: semaphore, GPFIFO ring and fence pushes (see ctx.c) */
   struct nvkmd_mem *ring_mem;
   /* Sysmem: error notifier */
   struct nvkmd_mem *notifier_mem;
   /* VRAM: USERD (GP_PUT/GP_GET) */
   struct nvkmd_mem *userd_mem;

   /* Next GPFIFO entry to write, and the last one handed to the GPU */
   uint32_t put;
   uint32_t kicked_put;

   uint64_t seqno_submitted;

   /* GPU-side signaling: an RM semaphore surface (slot 0 tracks the
    * seqno) bound to the channel's non-stall interrupt, and the nvidia-drm
    * fence context on render_fd that turns "seqno >= N" into dma-fences.
    * h_fence_ctx == 0 means we fall back to signaling on the CPU.
    */
   struct nvkmd_mem *semsurf_mem;
   nvrm_handle h_semsurf;
   uint32_t semsurf_notify_index;
   uint32_t h_fence_ctx;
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
