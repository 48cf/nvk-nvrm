/*
 * Copyright © 2026
 * SPDX-License-Identifier: MIT
 */

#include "nvkmd_nvrm.h"

#include "vk_drm_syncobj.h"
#include "vk_log.h"
#include "vk_sync.h"
#include "util/log.h"

#include <xf86drm.h>

#define NVKMD_NVRM_MAX_SYNCS 64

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
 * Exec context (stub, see nvkmd_nvrm.h)
 */

static void
nvkmd_nvrm_exec_ctx_destroy(struct nvkmd_ctx *ctx)
{
   FREE(nvkmd_nvrm_exec_ctx(ctx));
}

static VkResult
nvkmd_nvrm_exec_ctx_exec(struct nvkmd_ctx *ctx,
                         struct vk_object_base *log_obj,
                         uint32_t exec_count,
                         const struct nvkmd_ctx_exec *execs)
{
   static bool warned = false;
   if (!warned) {
      mesa_logw("nvrm: GPU command submission is not implemented yet; "
                "pushes are dropped");
      warned = true;
   }

   return VK_SUCCESS;
}

const struct nvkmd_ctx_ops nvkmd_nvrm_exec_ctx_ops = {
   .destroy = nvkmd_nvrm_exec_ctx_destroy,
   .wait = nvrm_cpu_wait,
   .exec = nvkmd_nvrm_exec_ctx_exec,
   .signal = nvrm_cpu_signal,
   .flush = nvrm_ctx_nop,
   .sync = nvrm_ctx_nop,
};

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

      struct nvkmd_nvrm_exec_ctx *ctx = CALLOC_STRUCT(nvkmd_nvrm_exec_ctx);
      if (ctx == NULL)
         return vk_error(log_obj, VK_ERROR_OUT_OF_HOST_MEMORY);

      ctx->base.ops = &nvkmd_nvrm_exec_ctx_ops;
      ctx->base.dev = dev;
      *ctx_out = &ctx->base;
   }

   return VK_SUCCESS;
}
