/*
 * Copyright © 2026
 * SPDX-License-Identifier: MIT
 */

#include "nvkmd_nvrm.h"

#include "vk_drm_syncobj.h"
#include "vk_log.h"
#include "vk_sync.h"
#include "util/log.h"

#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <stdlib.h>
#include <time.h>
#include <xf86drm.h>

#undef Status /* Xlib */

#include "nvtypes.h"
#include "nvos.h"
#include "nvstatus.h"
#include "alloc/alloc_channel.h"
#include "class/cl2080.h"
#include "class/cl9067.h"
#include "class/cla06c.h"
#include "class/clb0b5sw.h"
#include "class/cl00da.h"
#include "ctrl/ctrl00da.h"
#include "ctrl/ctrl2080/ctrl2080ce.h"
#include "ctrl/ctrl2080/ctrl2080gpu.h"
#include "ctrl/ctrla06f/ctrla06fgpfifo.h"
#include "ctrl/ctrlc36f.h"

#define NVKMD_NVRM_MAX_SYNCS 64

/* nvidia-drm semaphore surface fences (nv_drm_common_ioctl.h,
 * nvkms-kapi-private.h)
 */
#define DRM_NVIDIA_SEMSURF_FENCE_CTX_CREATE         0x14
#define DRM_NVIDIA_SEMSURF_FENCE_CREATE             0x15
#define DRM_NVIDIA_SEMSURF_EXPORT_TO_SYNCOBJ_POINT  0x1d

struct drm_nvidia_semsurf_fence_ctx_create_params {
   uint64_t index;
   uint64_t nvkms_params_ptr;
   uint64_t nvkms_params_size;
   uint32_t handle;
   uint32_t __pad;
};

struct drm_nvidia_semsurf_fence_create_params {
   uint32_t fence_context_handle;
   uint32_t timeout_value_ms;
   uint64_t wait_value;
   int32_t fd;
   uint32_t __pad;
};

struct drm_nvidia_semsurf_export_to_syncobj_point_params {
   uint32_t fence_context_handle;
   uint32_t syncobj_handle;
   uint64_t wait_value;
   uint64_t syncobj_point;
};

struct NvKmsKapiPrivImportSemaphoreSurfaceParams {
   NvHandle hClient;
   NvHandle hSemaphoreSurface;
   NvU64 semaphoreSurfaceSize;
};

#define DRM_IOCTL_NVIDIA_SEMSURF_FENCE_CTX_CREATE \
   DRM_IOWR(DRM_COMMAND_BASE + DRM_NVIDIA_SEMSURF_FENCE_CTX_CREATE, \
            struct drm_nvidia_semsurf_fence_ctx_create_params)
#define DRM_IOCTL_NVIDIA_SEMSURF_FENCE_CREATE \
   DRM_IOWR(DRM_COMMAND_BASE + DRM_NVIDIA_SEMSURF_FENCE_CREATE, \
            struct drm_nvidia_semsurf_fence_create_params)
#define DRM_IOCTL_NVIDIA_SEMSURF_EXPORT_TO_SYNCOBJ_POINT \
   DRM_IOW(DRM_COMMAND_BASE + DRM_NVIDIA_SEMSURF_EXPORT_TO_SYNCOBJ_POINT, \
           struct drm_nvidia_semsurf_export_to_syncobj_point_params)

#define SEMSURF_SIZE_B 4096

static int
render_fd(struct nvkmd_ctx *ctx)
{
   return nvkmd_nvrm_pdev(ctx->dev->pdev)->render_fd;
}

/* Waits on the CPU for all the given syncs to signal. */
static VkResult
nvrm_cpu_wait(struct nvkmd_ctx *ctx, struct vk_object_base *log_obj,
              uint32_t wait_count, const struct vk_sync_wait *waits)
{
   for (uint32_t base = 0; base < wait_count; base += NVKMD_NVRM_MAX_SYNCS) {
      const uint32_t n = MIN2(wait_count - base, NVKMD_NVRM_MAX_SYNCS);
      uint32_t handles[NVKMD_NVRM_MAX_SYNCS];
      uint64_t points[NVKMD_NVRM_MAX_SYNCS];

      for (uint32_t i = 0; i < n; i++) {
         struct vk_drm_syncobj *s = vk_sync_as_drm_syncobj(waits[base + i].sync);
         assert(s != NULL);
         handles[i] = s->syncobj;
         points[i] = waits[base + i].wait_value;
      }

      int err = drmSyncobjTimelineWait(render_fd(ctx), handles, points, n,
                                       INT64_MAX,
                                       DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL |
                                       DRM_SYNCOBJ_WAIT_FLAGS_WAIT_FOR_SUBMIT,
                                       NULL);
      if (err)
         return vk_errorf(log_obj, VK_ERROR_DEVICE_LOST,
                          "nvrm: syncobj wait failed: %m");
   }

   return VK_SUCCESS;
}

/* Signals all the given syncs from the CPU. */
static VkResult
nvrm_cpu_signal(struct nvkmd_ctx *ctx, struct vk_object_base *log_obj,
                uint32_t signal_count, const struct vk_sync_signal *signals)
{
   for (uint32_t i = 0; i < signal_count; i++) {
      struct vk_drm_syncobj *s = vk_sync_as_drm_syncobj(signals[i].sync);
      assert(s != NULL);

      int err;
      if (signals[i].signal_value != 0) {
         err = drmSyncobjTimelineSignal(render_fd(ctx), &s->syncobj,
                                        (uint64_t *)&signals[i].signal_value, 1);
      } else {
         err = drmSyncobjSignal(render_fd(ctx), &s->syncobj, 1);
      }
      if (err)
         return vk_errorf(log_obj, VK_ERROR_DEVICE_LOST,
                          "nvrm: syncobj signal failed: %m");
   }

   return VK_SUCCESS;
}

static VkResult
nvrm_ctx_nop(struct nvkmd_ctx *ctx, struct vk_object_base *log_obj)
{
   return VK_SUCCESS;
}

/*
 * Bind context
 */

static void
nvkmd_nvrm_bind_ctx_destroy(struct nvkmd_ctx *ctx)
{
   FREE(nvkmd_nvrm_bind_ctx(ctx));
}

static VkResult
nvkmd_nvrm_bind_ctx_bind(struct nvkmd_ctx *ctx,
                         struct vk_object_base *log_obj,
                         uint32_t bind_count,
                         const struct nvkmd_ctx_bind *binds)
{
   for (uint32_t i = 0; i < bind_count; i++) {
      const struct nvkmd_ctx_bind *b = &binds[i];
      VkResult result;
      if (b->op == NVKMD_BIND_OP_BIND) {
         /* Queue binds replace whatever was bound before, but RM refuses
          * to map over existing mappings.  Unbinding an empty range fails,
          * which is fine.
          */
         b->va->ops->unbind(b->va, NULL, b->va_offset_B, b->range_B);
         result = b->va->ops->bind_mem(b->va, log_obj, b->va_offset_B,
                                       b->mem, b->mem_offset_B, b->range_B);
      } else {
         result = b->va->ops->unbind(b->va, log_obj,
                                     b->va_offset_B, b->range_B);
      }
      if (result != VK_SUCCESS)
         return result;
   }

   return VK_SUCCESS;
}

const struct nvkmd_ctx_ops nvkmd_nvrm_bind_ctx_ops = {
   .destroy = nvkmd_nvrm_bind_ctx_destroy,
   .wait = nvrm_cpu_wait,
   .bind = nvkmd_nvrm_bind_ctx_bind,
   .signal = nvrm_cpu_signal,
   .flush = nvrm_ctx_nop,
   .sync = nvrm_ctx_nop,
};

/*
 * Exec context
 *
 * ring_mem layout (sysmem, GPU VA mapped, CPU mapped):
 *
 *   SEM_OFF     u64 sequence number, written by host semaphore releases
 *   GPFIFO_OFF  NVKMD_NVRM_GPFIFO_ENTRIES 8-byte GP entries
 *   FENCE_OFF   one FENCE_SLOT_B push per GP entry, holding the semaphore
 *               release appended by each flush.  A slot is indexed by the
 *               GP entry that points at it, so it can't be reused before
 *               the GPU has consumed it.
 */

#define RING_SIZE_B     (256 * 1024)
#define SEM_OFF         0x0
#define GPFIFO_OFF      0x1000
#define FENCE_OFF       0x4000
#define FENCE_SLOT_B    128

static_assert(GPFIFO_OFF + NVKMD_NVRM_GPFIFO_ENTRIES * 8 <= FENCE_OFF,
              "GPFIFO overlaps fence slots");
static_assert(FENCE_OFF + NVKMD_NVRM_GPFIFO_ENTRIES * FENCE_SLOT_B <=
              RING_SIZE_B, "ring buffer too small");
static_assert((NVKMD_NVRM_GPFIFO_ENTRIES &
               (NVKMD_NVRM_GPFIFO_ENTRIES - 1)) == 0,
              "GPFIFO size must be a power of two");

/* clc56f.h */
#define USERD_GP_GET_DW         (0x88 / 4)
#define USERD_GP_PUT_DW         (0x8c / 4)
#define GP_ENTRY1_LENGTH_SHIFT  10
#define GP_ENTRY1_SYNC_WAIT     (1u << 31)
#define NVC56F_SEM_ADDR_LO      0x5c
#define SEM_EXECUTE_RELEASE_WFI_64BIT \
   (0x1 /* OPERATION_RELEASE */ | (1u << 20) /* RELEASE_WFI_EN */ | \
    (1u << 24) /* PAYLOAD_SIZE_64BIT */)
#define SEM_EXECUTE_RELEASE_WFI_32BIT \
   (0x1 /* OPERATION_RELEASE */ | (1u << 20) /* RELEASE_WFI_EN */)
#define NVC56F_NON_STALL_INTERRUPT 0x20
#define NVC56F_MEM_OP_A            0x28
#define NVC56F_MEM_OP_D_OPERATION_MEMBAR (0x5u << 27)
#define NVC56F_WFI                 0x78
#define NVC56F_WFI_SCOPE_ALL       0x1
#define NVC361_NOTIFY_CHANNEL_PENDING 0x90

static inline void *
ring_map(struct nvkmd_nvrm_exec_ctx *ctx)
{
   return ctx->ring_mem->map;
}

static inline volatile uint32_t *
userd(struct nvkmd_nvrm_exec_ctx *ctx)
{
   return ctx->userd_mem->map;
}

static inline uint64_t
seqno_completed(struct nvkmd_nvrm_exec_ctx *ctx)
{
   return __atomic_load_n((uint64_t *)((char *)ring_map(ctx) + SEM_OFF),
                          __ATOMIC_ACQUIRE);
}

/* NvNotification[0] of the error notifier: status != 0 means RM killed the
 * channel (robust channel recovery).  info32 is the Xid.
 */
static VkResult
check_channel_error(struct nvkmd_nvrm_exec_ctx *ctx,
                    struct vk_object_base *log_obj)
{
   const volatile uint8_t *n = ctx->notifier_mem->map;
   const uint16_t status = *(volatile uint16_t *)(n + 14);
   if (likely(status == 0))
      return VK_SUCCESS;

   const uint32_t info32 = *(volatile uint32_t *)(n + 8);
   const uint16_t info16 = *(volatile uint16_t *)(n + 12);
   return vk_errorf(log_obj, VK_ERROR_DEVICE_LOST,
                    "nvrm: channel error (Xid %u, engine %u, status 0x%x)",
                    info32, info16, status);
}

static void
backoff(uint32_t *iter)
{
   if (*iter < 1000) {
      __builtin_ia32_pause();
   } else {
      const struct timespec ts = { .tv_nsec = *iter < 10000 ? 10000 : 200000 };
      nanosleep(&ts, NULL);
   }
   (*iter)++;
}

static VkResult
wait_seqno(struct nvkmd_nvrm_exec_ctx *ctx, struct vk_object_base *log_obj,
           uint64_t seqno)
{
   for (uint32_t iter = 0; seqno_completed(ctx) < seqno; ) {
      VkResult result = check_channel_error(ctx, log_obj);
      if (result != VK_SUCCESS)
         return result;
      backoff(&iter);
   }

   return VK_SUCCESS;
}

static void
kick(struct nvkmd_nvrm_exec_ctx *ctx)
{
   if (ctx->put == ctx->kicked_put)
      return;

   /* GP entries and pushes are in cached sysmem; make them visible before
    * GP_PUT, and GP_PUT (WC through BAR1) before the doorbell.
    */
   __atomic_thread_fence(__ATOMIC_SEQ_CST);
   userd(ctx)[USERD_GP_PUT_DW] = ctx->put;
   __builtin_ia32_sfence();
   ctx->doorbell[NVC361_NOTIFY_CHANNEL_PENDING / 4] = ctx->work_submit_token;

   ctx->kicked_put = ctx->put;
}

static uint32_t
ring_free(struct nvkmd_nvrm_exec_ctx *ctx)
{
   const uint32_t get = userd(ctx)[USERD_GP_GET_DW];
   const uint32_t used = (ctx->put - get) & (NVKMD_NVRM_GPFIFO_ENTRIES - 1);
   return NVKMD_NVRM_GPFIFO_ENTRIES - 1 - used;
}

static VkResult
wait_ring_space(struct nvkmd_nvrm_exec_ctx *ctx,
                struct vk_object_base *log_obj, uint32_t count)
{
   assert(count < NVKMD_NVRM_GPFIFO_ENTRIES);

   if (ring_free(ctx) >= count)
      return VK_SUCCESS;

   /* Let the GPU make progress on what we've queued so far */
   kick(ctx);

   for (uint32_t iter = 0; ring_free(ctx) < count; ) {
      VkResult result = check_channel_error(ctx, log_obj);
      if (result != VK_SUCCESS)
         return result;
      backoff(&iter);
   }

   return VK_SUCCESS;
}

static void
write_gp_entry(struct nvkmd_nvrm_exec_ctx *ctx, uint64_t addr,
               uint32_t size_B, bool sync_wait)
{
   assert(addr % 4 == 0 && size_B % 4 == 0);
   assert(size_B / 4 < (1u << 21));

   uint32_t *entry = (uint32_t *)((char *)ring_map(ctx) + GPFIFO_OFF) +
                     ctx->put * 2;
   entry[0] = (uint32_t)addr;
   entry[1] = (uint32_t)(addr >> 32) |
              ((size_B / 4) << GP_ENTRY1_LENGTH_SHIFT) |
              (sync_wait ? GP_ENTRY1_SYNC_WAIT : 0);

   ctx->put = (ctx->put + 1) & (NVKMD_NVRM_GPFIFO_ENTRIES - 1);
}

static void
nvkmd_nvrm_exec_ctx_destroy(struct nvkmd_ctx *_ctx)
{
   struct nvkmd_nvrm_exec_ctx *ctx = nvkmd_nvrm_exec_ctx(_ctx);
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(_ctx->dev->pdev);

   /* Don't pull memory out from under a running channel */
   if (ctx->h_channel) {
      kick(ctx);
      wait_seqno(ctx, NULL, ctx->seqno_submitted);
   }

   if (ctx->h_fence_ctx)
      drmCloseBufferHandle(pdev->render_fd, ctx->h_fence_ctx);
   if (ctx->h_semsurf)
      nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client, pdev->h_subdevice,
                      ctx->h_semsurf);

   /* Freeing the TSG frees the subcontext, channel and engine objects */
   if (ctx->h_tsg)
      nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client, pdev->h_device,
                      ctx->h_tsg);

   if (ctx->userd_mem)
      nvkmd_mem_unref(ctx->userd_mem);
   if (ctx->notifier_mem)
      nvkmd_mem_unref(ctx->notifier_mem);
   if (ctx->ring_mem)
      nvkmd_mem_unref(ctx->ring_mem);
   if (ctx->semsurf_mem)
      nvkmd_mem_unref(ctx->semsurf_mem);

   FREE(ctx);
}

static VkResult
nvkmd_nvrm_exec_ctx_exec(struct nvkmd_ctx *_ctx,
                         struct vk_object_base *log_obj,
                         uint32_t exec_count,
                         const struct nvkmd_ctx_exec *execs)
{
   struct nvkmd_nvrm_exec_ctx *ctx = nvkmd_nvrm_exec_ctx(_ctx);

   for (uint32_t i = 0; i < exec_count; i++) {
      /* +1 for the fence appended by the next flush.  Incomplete pushes
       * continue into the next entry; since we only kick between them when
       * the ring is full, the GPU just stalls on the split method.
       */
      VkResult result = wait_ring_space(ctx, log_obj, 2);
      if (result != VK_SUCCESS)
         return result;

      write_gp_entry(ctx, execs[i].addr, execs[i].size_B,
                     execs[i].no_prefetch);
   }

   return VK_SUCCESS;
}

static VkResult
nvkmd_nvrm_exec_ctx_flush(struct nvkmd_ctx *_ctx,
                          struct vk_object_base *log_obj)
{
   struct nvkmd_nvrm_exec_ctx *ctx = nvkmd_nvrm_exec_ctx(_ctx);

   if (ctx->put == ctx->kicked_put)
      return check_channel_error(ctx, log_obj);

   VkResult result = wait_ring_space(ctx, log_obj, 1);
   if (result != VK_SUCCESS)
      return result;

   const uint64_t seqno = ++ctx->seqno_submitted;
   const uint64_t sem_va = ctx->ring_mem->va->addr + SEM_OFF;

   /* Host methods ignore the subchannel.  One incrementing method header
    * covering SEM_ADDR_LO..SEM_EXECUTE.
    */
   const uint32_t slot_off = FENCE_OFF + ctx->put * FENCE_SLOT_B;
   uint32_t *push = (uint32_t *)((char *)ring_map(ctx) + slot_off);
   uint32_t dw = 0;

   /* Wait for the engine to go idle, then make all of its writes visible
    * (to other engines, other clients and the CPU) before any fence value
    * lands.  RELEASE_WFI alone doesn't order the engine's memory writes
    * against the semaphore write.
    */
   push[dw++] = (1u << 29) | (1u << 16) | (NVC56F_WFI >> 2);
   push[dw++] = NVC56F_WFI_SCOPE_ALL;
   push[dw++] = (1u << 29) | (4u << 16) | (NVC56F_MEM_OP_A >> 2);
   push[dw++] = 0;
   push[dw++] = 0;
   push[dw++] = 0; /* MEM_OP_C: MEMBAR_TYPE_SYS_MEMBAR */
   push[dw++] = NVC56F_MEM_OP_D_OPERATION_MEMBAR;

   push[dw++] = (1u << 29) /* SEC_OP_INC_METHOD */ | (5u << 16) |
                (NVC56F_SEM_ADDR_LO >> 2);
   push[dw++] = (uint32_t)sem_va;
   push[dw++] = (uint32_t)(sem_va >> 32) & 0xff;
   push[dw++] = (uint32_t)seqno;
   push[dw++] = (uint32_t)(seqno >> 32);
   push[dw++] = SEM_EXECUTE_RELEASE_WFI_64BIT;

   if (ctx->h_fence_ctx) {
      struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(_ctx->dev->pdev);
      const uint64_t ss_va = ctx->semsurf_mem->va->addr;

      /* With 32-bit semaphores, RM and nvidia-drm extend the value using
       * the max submitted value, which has to be published first.
       */
      if (!pdev->semsurf_64bit) {
         uint64_t *max_submitted = (uint64_t *)
            ((char *)ctx->semsurf_mem->map + pdev->semsurf_max_submitted_offset);
         __atomic_store_n(max_submitted, seqno, __ATOMIC_RELEASE);
      }

      push[dw++] = (1u << 29) | (5u << 16) | (NVC56F_SEM_ADDR_LO >> 2);
      push[dw++] = (uint32_t)ss_va;
      push[dw++] = (uint32_t)(ss_va >> 32) & 0xff;
      push[dw++] = (uint32_t)seqno;
      push[dw++] = (uint32_t)(seqno >> 32);
      push[dw++] = pdev->semsurf_64bit ? SEM_EXECUTE_RELEASE_WFI_64BIT
                                       : SEM_EXECUTE_RELEASE_WFI_32BIT;
      /* Wakes up RM, which checks the semaphore surface's waiters */
      push[dw++] = (1u << 29) | (1u << 16) | (NVC56F_NON_STALL_INTERRUPT >> 2);
      push[dw++] = 0;
   }
   assert(dw * 4 <= FENCE_SLOT_B);

   write_gp_entry(ctx, ctx->ring_mem->va->addr + slot_off, dw * 4, false);
   kick(ctx);

   return check_channel_error(ctx, log_obj);
}

static VkResult
nvkmd_nvrm_exec_ctx_sync(struct nvkmd_ctx *_ctx,
                         struct vk_object_base *log_obj)
{
   struct nvkmd_nvrm_exec_ctx *ctx = nvkmd_nvrm_exec_ctx(_ctx);

   VkResult result = nvkmd_nvrm_exec_ctx_flush(_ctx, log_obj);
   if (result != VK_SUCCESS)
      return result;

   return wait_seqno(ctx, log_obj, ctx->seqno_submitted);
}

/* Attaches "seqno reached" dma-fences from the semaphore surface to the
 * syncobjs, so nothing waits on the CPU.  Without a fence context, block
 * until the GPU is done and signal on the CPU.
 */
static VkResult
nvkmd_nvrm_exec_ctx_signal(struct nvkmd_ctx *_ctx,
                           struct vk_object_base *log_obj,
                           uint32_t signal_count,
                           const struct vk_sync_signal *signals)
{
   struct nvkmd_nvrm_exec_ctx *ctx = nvkmd_nvrm_exec_ctx(_ctx);
   VkResult result;

   if (!ctx->h_fence_ctx) {
      result = nvkmd_nvrm_exec_ctx_sync(_ctx, log_obj);
      if (result != VK_SUCCESS)
         return result;

      return nvrm_cpu_signal(_ctx, log_obj, signal_count, signals);
   }

   result = nvkmd_nvrm_exec_ctx_flush(_ctx, log_obj);
   if (result != VK_SUCCESS)
      return result;

   const uint64_t seqno = ctx->seqno_submitted;
   for (uint32_t i = 0; i < signal_count; i++) {
      struct vk_drm_syncobj *s = vk_sync_as_drm_syncobj(signals[i].sync);
      assert(s != NULL);

      if (s->base.flags & VK_SYNC_IS_TIMELINE) {
         struct drm_nvidia_semsurf_export_to_syncobj_point_params p = {
            .fence_context_handle = ctx->h_fence_ctx,
            .syncobj_handle = s->syncobj,
            .wait_value = seqno,
            .syncobj_point = signals[i].signal_value,
         };
         if (drmIoctl(render_fd(_ctx),
                      DRM_IOCTL_NVIDIA_SEMSURF_EXPORT_TO_SYNCOBJ_POINT, &p)) {
            return vk_errorf(log_obj, VK_ERROR_DEVICE_LOST,
                             "nvrm: SEMSURF_EXPORT_TO_SYNCOBJ_POINT: %m");
         }
      } else {
         struct drm_nvidia_semsurf_fence_create_params p = {
            .fence_context_handle = ctx->h_fence_ctx,
            .wait_value = seqno,
         };
         if (drmIoctl(render_fd(_ctx),
                      DRM_IOCTL_NVIDIA_SEMSURF_FENCE_CREATE, &p)) {
            return vk_errorf(log_obj, VK_ERROR_DEVICE_LOST,
                             "nvrm: SEMSURF_FENCE_CREATE: %m");
         }
         int err = drmSyncobjImportSyncFile(render_fd(_ctx), s->syncobj, p.fd);
         close(p.fd);
         if (err) {
            return vk_errorf(log_obj, VK_ERROR_DEVICE_LOST,
                             "nvrm: syncobj sync_file import: %m");
         }
      }
   }

   return VK_SUCCESS;
}

const struct nvkmd_ctx_ops nvkmd_nvrm_exec_ctx_ops = {
   .destroy = nvkmd_nvrm_exec_ctx_destroy,
   .wait = nvrm_cpu_wait,
   .exec = nvkmd_nvrm_exec_ctx_exec,
   .signal = nvkmd_nvrm_exec_ctx_signal,
   .flush = nvkmd_nvrm_exec_ctx_flush,
   .sync = nvkmd_nvrm_exec_ctx_sync,
};

#define CTX_RM_ERR(log_obj, st, what)                                    \
   vk_errorf(log_obj, VK_ERROR_INITIALIZATION_FAILED,                    \
             "nvrm: %s failed: %s", what, nvkmd_nvrm_status_str(st))

static uint32_t
query_grce(struct nvkmd_nvrm_pdev *pdev, uint32_t gpfifo_cls,
           uint32_t *engine_out)
{
   NV2080_CTRL_GPU_GET_ENGINE_PARTNERLIST_PARAMS p = {
      .engineType = NV2080_ENGINE_TYPE_GR0,
      .partnershipClassId = gpfifo_cls,
      .runqueue = 0,
   };
   uint32_t st = nvkmd_nvrm_control(pdev->ctl_fd, pdev->h_client,
                                    pdev->h_subdevice,
                                    NV2080_CTRL_CMD_GPU_GET_ENGINE_PARTNERLIST,
                                    &p, sizeof(p));
   if (st == NV_OK && p.numPartners == 0)
      st = NV_ERR_NOT_SUPPORTED;
   if (st == NV_OK)
      *engine_out = p.partnerList[0];
   return st;
}

/* Picks an async (non-GR) copy engine for copy-only contexts.  Those can't
 * share a GR channel's GRCE: the channel's host WFI only waits for GR, so
 * fences on it could signal before the copies land.
 */
static uint32_t
query_async_ce(struct nvkmd_nvrm_pdev *pdev, uint32_t *engine_out)
{
   NV2080_CTRL_GPU_GET_ENGINES_V2_PARAMS *engines =
      calloc(1, sizeof(*engines));
   if (engines == NULL)
      return NV_ERR_NO_MEMORY;

   uint32_t st = nvkmd_nvrm_control(pdev->ctl_fd, pdev->h_client,
                                    pdev->h_subdevice,
                                    NV2080_CTRL_CMD_GPU_GET_ENGINES_V2,
                                    engines, sizeof(*engines));
   if (st == NV_OK)
      st = NV_ERR_NOT_SUPPORTED;

   for (uint32_t i = 0; i < engines->engineCount; i++) {
      const uint32_t engine = engines->engineList[i];
      if (!NV2080_ENGINE_TYPE_IS_COPY(engine))
         continue;

      NV2080_CTRL_CE_GET_CAPS_V2_PARAMS caps = { .ceEngineType = engine };
      if (nvkmd_nvrm_control(pdev->ctl_fd, pdev->h_client, pdev->h_subdevice,
                             NV2080_CTRL_CMD_CE_GET_CAPS_V2,
                             &caps, sizeof(caps)) != NV_OK)
         continue;
      if (NV2080_CTRL_CE_GET_CAP(caps.capsTbl, NV2080_CTRL_CE_CAPS_CE_GRCE))
         continue;

      *engine_out = engine;
      st = NV_OK;
      break;
   }

   free(engines);
   return st;
}

/* Sets up GPU-side signaling.  Failure isn't fatal: signal() falls back to
 * waiting on the CPU.
 */
static void
setup_semsurf(struct nvkmd_nvrm_exec_ctx *ctx, uint32_t engine_type)
{
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(ctx->base.dev->pdev);
   uint32_t st;

   if (!pdev->semsurf_supported || getenv("NVKMD_NVRM_CPU_SIGNAL"))
      return;

   if (nvkmd_dev_alloc_mapped_mem(ctx->base.dev, NULL, SEMSURF_SIZE_B, 0,
                                  NVKMD_MEM_GART, NVKMD_MEM_MAP_RDWR,
                                  &ctx->semsurf_mem) != VK_SUCCESS)
      return;
   memset(ctx->semsurf_mem->map, 0, SEMSURF_SIZE_B);

   const nvrm_handle h_mem = nvkmd_nvrm_mem(ctx->semsurf_mem)->h_mem;
   NV_SEMAPHORE_SURFACE_ALLOC_PARAMETERS ap = {
      .hSemaphoreMem = h_mem,
      .hMaxSubmittedMem = pdev->semsurf_64bit ? 0 : h_mem,
   };
   ctx->h_semsurf = nvkmd_nvrm_alloc_handle(pdev);
   st = nvkmd_nvrm_alloc(pdev->ctl_fd, pdev->h_client, pdev->h_subdevice,
                         &ctx->h_semsurf, NV_SEMAPHORE_SURFACE,
                         &ap, sizeof(ap));
   if (st != NV_OK) {
      mesa_logw("nvrm: NV_SEMAPHORE_SURFACE alloc failed (%s), signaling "
                "on the CPU", nvkmd_nvrm_status_str(st));
      ctx->h_semsurf = 0;
      return;
   }

   ctx->semsurf_notify_index =
      engine_type == NV2080_ENGINE_TYPE_GR0 ?
      NV2080_NOTIFIERS_GRAPHICS :
      NV2080_NOTIFIERS_CE(engine_type - NV2080_ENGINE_TYPE_COPY0);
   NV_SEMAPHORE_SURFACE_CTRL_BIND_CHANNEL_PARAMS bp = {
      .hChannel = ctx->h_channel,
      .numNotifyIndices = 1,
      .notifyIndices = { ctx->semsurf_notify_index },
   };
   st = nvkmd_nvrm_control(pdev->ctl_fd, pdev->h_client, ctx->h_semsurf,
                           NV_SEMAPHORE_SURFACE_CTRL_CMD_BIND_CHANNEL,
                           &bp, sizeof(bp));
   if (st != NV_OK) {
      mesa_logw("nvrm: semaphore surface BIND_CHANNEL failed (%s), "
                "signaling on the CPU", nvkmd_nvrm_status_str(st));
      return;
   }

   struct NvKmsKapiPrivImportSemaphoreSurfaceParams kp = {
      .hClient = pdev->h_client,
      .hSemaphoreSurface = ctx->h_semsurf,
      .semaphoreSurfaceSize = SEMSURF_SIZE_B,
   };
   struct drm_nvidia_semsurf_fence_ctx_create_params cp = {
      .index = 0,
      .nvkms_params_ptr = (uintptr_t)&kp,
      .nvkms_params_size = sizeof(kp),
   };
   if (drmIoctl(pdev->render_fd, DRM_IOCTL_NVIDIA_SEMSURF_FENCE_CTX_CREATE,
                &cp)) {
      mesa_logw("nvrm: SEMSURF_FENCE_CTX_CREATE failed (%m), signaling on "
                "the CPU");
      return;
   }

   ctx->h_fence_ctx = cp.handle;
}

static VkResult
create_exec_ctx(struct nvkmd_dev *_dev, struct vk_object_base *log_obj,
                enum nvkmd_engines engines, struct nvkmd_ctx **ctx_out)
{
   struct nvkmd_nvrm_dev *dev = nvkmd_nvrm_dev(_dev);
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(_dev->pdev);
   const struct nv_device_info *info = &pdev->base.dev_info;
   VkResult result;
   uint32_t st;

   if (engines & NVKMD_ENGINE_VDEC) {
      return vk_errorf(log_obj, VK_ERROR_FEATURE_NOT_PRESENT,
                       "nvrm: video decode is not implemented yet");
   }

   struct nvkmd_nvrm_exec_ctx *ctx = CALLOC_STRUCT(nvkmd_nvrm_exec_ctx);
   if (ctx == NULL)
      return vk_error(log_obj, VK_ERROR_OUT_OF_HOST_MEMORY);

   ctx->base.ops = &nvkmd_nvrm_exec_ctx_ops;
   ctx->base.dev = _dev;

   result = nvkmd_dev_alloc_mapped_mem(_dev, log_obj, RING_SIZE_B, 0,
                                       NVKMD_MEM_GART, NVKMD_MEM_MAP_RDWR,
                                       &ctx->ring_mem);
   if (result != VK_SUCCESS)
      goto fail;
   memset(ring_map(ctx), 0, RING_SIZE_B);

   result = nvkmd_dev_alloc_mapped_mem(_dev, log_obj, 4096, 0,
                                       NVKMD_MEM_GART, NVKMD_MEM_MAP_RDWR,
                                       &ctx->notifier_mem);
   if (result != VK_SUCCESS)
      goto fail;
   memset(ctx->notifier_mem->map, 0, 4096);

   /* USERD in VRAM, GPFIFO in sysmem (like UVM); RM itself avoids sysmem
    * USERD with VRAM GPFIFOs.  Zero it ourselves, GSP-RM doesn't.
    */
   result = nvkmd_dev_alloc_mapped_mem(_dev, log_obj, 4096, 0,
                                       NVKMD_MEM_VRAM, NVKMD_MEM_MAP_RDWR,
                                       &ctx->userd_mem);
   if (result != VK_SUCCESS)
      goto fail;
   for (uint32_t i = 0; i < 512 / 4; i++)
      userd(ctx)[i] = 0;

   /* Copy-only contexts run on an async CE, everything else on GR (with
    * copies going to its GRCE).
    */
   uint32_t engine_type = NV2080_ENGINE_TYPE_GR0;
   if (engines == NVKMD_ENGINE_COPY) {
      st = query_async_ce(pdev, &engine_type);
      if (st != NV_OK) {
         result = CTX_RM_ERR(log_obj, st, "finding an async copy engine");
         goto fail;
      }
   }

   NV_CHANNEL_GROUP_ALLOCATION_PARAMETERS tsg = {
      .hVASpace = dev->h_vaspace,
      .engineType = engine_type,
   };
   ctx->h_tsg = nvkmd_nvrm_alloc_handle(pdev);
   st = nvkmd_nvrm_alloc(pdev->ctl_fd, pdev->h_client, pdev->h_device,
                         &ctx->h_tsg, KEPLER_CHANNEL_GROUP_A,
                         &tsg, sizeof(tsg));
   if (st != NV_OK) {
      ctx->h_tsg = 0;
      result = CTX_RM_ERR(log_obj, st, "alloc KEPLER_CHANNEL_GROUP_A");
      goto fail;
   }

   /* Subcontexts only exist on GR; CE channels use the TSG's VA space */
   if (engine_type == NV2080_ENGINE_TYPE_GR0) {
      NV_CTXSHARE_ALLOCATION_PARAMETERS ctxshare = {
         .hVASpace = dev->h_vaspace,
         .flags = NV_CTXSHARE_ALLOCATION_FLAGS_SUBCONTEXT_SYNC,
      };
      ctx->h_ctxshare = nvkmd_nvrm_alloc_handle(pdev);
      st = nvkmd_nvrm_alloc(pdev->ctl_fd, pdev->h_client, ctx->h_tsg,
                            &ctx->h_ctxshare, FERMI_CONTEXT_SHARE_A,
                            &ctxshare, sizeof(ctxshare));
      if (st != NV_OK) {
         ctx->h_ctxshare = 0;
         result = CTX_RM_ERR(log_obj, st, "alloc FERMI_CONTEXT_SHARE_A");
         goto fail;
      }
   }

   NV_CHANNEL_ALLOC_PARAMS *chan = calloc(1, sizeof(*chan));
   if (chan == NULL) {
      result = vk_error(log_obj, VK_ERROR_OUT_OF_HOST_MEMORY);
      goto fail;
   }
   chan->hObjectError = nvkmd_nvrm_mem(ctx->notifier_mem)->h_mem;
   chan->gpFifoOffset = ctx->ring_mem->va->addr + GPFIFO_OFF;
   chan->gpFifoEntries = NVKMD_NVRM_GPFIFO_ENTRIES;
   chan->hContextShare = ctx->h_ctxshare;
   chan->hUserdMemory[0] = nvkmd_nvrm_mem(ctx->userd_mem)->h_mem;
   chan->userdOffset[0] = 0;
   chan->engineType = engine_type;

   ctx->h_channel = nvkmd_nvrm_alloc_handle(pdev);
   st = nvkmd_nvrm_alloc(pdev->ctl_fd, pdev->h_client, ctx->h_tsg,
                         &ctx->h_channel, info->cls_gpfifo,
                         chan, sizeof(*chan));
   free(chan);
   if (st != NV_OK) {
      ctx->h_channel = 0;
      result = CTX_RM_ERR(log_obj, st, "alloc GPFIFO channel");
      goto fail;
   }

   /* Engine objects.  NVK binds them to subchannels with SET_OBJECT. */
   const struct {
      enum nvkmd_engines engine;
      uint16_t cls;
   } objs[] = {
      { NVKMD_ENGINE_3D,      info->cls_eng3d },
      { NVKMD_ENGINE_COMPUTE, info->cls_compute },
      { NVKMD_ENGINE_M2MF,    info->cls_m2mf },
      { NVKMD_ENGINE_2D,      info->cls_eng2d },
      { NVKMD_ENGINE_COPY,    info->cls_copy },
   };
   for (unsigned i = 0; i < ARRAY_SIZE(objs); i++) {
      if (!(engines & objs[i].engine) || objs[i].cls == 0)
         continue;

      NVB0B5_ALLOCATION_PARAMETERS ce = {
         .version = NVB0B5_ALLOCATION_PARAMETERS_VERSION_1,
      };
      void *params = NULL;
      uint32_t params_size = 0;
      if (objs[i].engine == NVKMD_ENGINE_COPY) {
         if (engine_type == NV2080_ENGINE_TYPE_GR0) {
            /* On a GR channel RM routes CE classes to the GR's partner CE */
            st = query_grce(pdev, info->cls_gpfifo, &ce.engineType);
            if (st != NV_OK) {
               result = CTX_RM_ERR(log_obj, st, "GET_ENGINE_PARTNERLIST");
               goto fail;
            }
         } else {
            ce.engineType = engine_type;
         }
         params = &ce;
         params_size = sizeof(ce);
      }

      nvrm_handle h = nvkmd_nvrm_alloc_handle(pdev);
      st = nvkmd_nvrm_alloc(pdev->ctl_fd, pdev->h_client, ctx->h_channel,
                            &h, objs[i].cls, params, params_size);
      if (st != NV_OK) {
         result = vk_errorf(log_obj, VK_ERROR_INITIALIZATION_FAILED,
                            "nvrm: alloc engine class 0x%04x failed: %s",
                            objs[i].cls, nvkmd_nvrm_status_str(st));
         goto fail;
      }
   }

   NVA06F_CTRL_GPFIFO_SCHEDULE_PARAMS sched = { .bEnable = NV_TRUE };
   st = nvkmd_nvrm_control(pdev->ctl_fd, pdev->h_client, ctx->h_channel,
                           NVA06F_CTRL_CMD_GPFIFO_SCHEDULE,
                           &sched, sizeof(sched));
   if (st != NV_OK) {
      result = CTX_RM_ERR(log_obj, st, "GPFIFO_SCHEDULE");
      goto fail;
   }

   NVC36F_CTRL_CMD_GPFIFO_GET_WORK_SUBMIT_TOKEN_PARAMS token = { 0 };
   st = nvkmd_nvrm_control(pdev->ctl_fd, pdev->h_client, ctx->h_channel,
                           NVC36F_CTRL_CMD_GPFIFO_GET_WORK_SUBMIT_TOKEN,
                           &token, sizeof(token));
   if (st != NV_OK) {
      result = CTX_RM_ERR(log_obj, st, "GET_WORK_SUBMIT_TOKEN");
      goto fail;
   }
   ctx->work_submit_token = token.workSubmitToken;

   result = nvkmd_nvrm_pdev_get_usermode(pdev, log_obj, &ctx->doorbell);
   if (result != VK_SUCCESS)
      goto fail;

   setup_semsurf(ctx, engine_type);

   *ctx_out = &ctx->base;

   return VK_SUCCESS;

fail:
   /* Nothing has been submitted yet */
   ctx->h_channel = 0;
   nvkmd_nvrm_exec_ctx_destroy(&ctx->base);
   return result;
}

VkResult
nvkmd_nvrm_create_ctx(struct nvkmd_dev *dev,
                      struct vk_object_base *log_obj,
                      enum nvkmd_engines engines,
                      struct nvkmd_ctx **ctx_out)
{
   if (engines == NVKMD_ENGINE_BIND) {
      struct nvkmd_nvrm_bind_ctx *ctx = CALLOC_STRUCT(nvkmd_nvrm_bind_ctx);
      if (ctx == NULL)
         return vk_error(log_obj, VK_ERROR_OUT_OF_HOST_MEMORY);

      ctx->base.ops = &nvkmd_nvrm_bind_ctx_ops;
      ctx->base.dev = dev;
      *ctx_out = &ctx->base;
   } else {
      assert(!(engines & NVKMD_ENGINE_BIND));
      return create_exec_ctx(dev, log_obj, engines, ctx_out);
   }

   return VK_SUCCESS;
}
