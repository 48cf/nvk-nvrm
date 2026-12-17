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
