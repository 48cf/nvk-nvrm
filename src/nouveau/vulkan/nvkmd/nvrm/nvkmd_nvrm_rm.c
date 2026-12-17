/*
 * Copyright © 2026
 * SPDX-License-Identifier: MIT
 */

#include "nvkmd_nvrm.h"

#include "util/u_atomic.h"

#include <errno.h>
#include <sys/ioctl.h>

#include "nvtypes.h"
#include "nvos.h"
#include "nvstatus.h"
#include "nv-ioctl.h"
#include "nv-ioctl-numbers.h"
#include "nv_escape.h"

/* Handles we hand out ourselves.  RM only requires them to be unique within
 * the client; pick a range that's easy to recognize in RM logs.
 */
#define NVKMD_NVRM_HANDLE_BASE 0xcafe0000u

nvrm_handle
nvkmd_nvrm_alloc_handle(struct nvkmd_nvrm_pdev *pdev)
{
   return NVKMD_NVRM_HANDLE_BASE + p_atomic_inc_return(&pdev->next_handle);
}

int
nvkmd_nvrm_ioctl(int fd, uint32_t nr, void *arg, size_t size)
{
   /* _IOC_SIZE is 14 bits; larger arguments would need NV_ESC_IOCTL_XFER_CMD */
   assert(size < (1u << _IOC_SIZEBITS));

   int ret;
   do {
      ret = ioctl(fd, _IOC(_IOC_READ | _IOC_WRITE, NV_IOCTL_MAGIC, nr, size),
                  arg);
   } while (ret == -1 && (errno == EINTR || errno == EAGAIN));

   return ret == -1 ? -errno : 0;
}

uint32_t
nvkmd_nvrm_alloc(int ctl_fd, nvrm_handle h_client, nvrm_handle h_parent,
                 nvrm_handle *h_new, uint32_t cls,
                 void *params, uint32_t params_size)
{
   NVOS21_PARAMETERS p = {
      .hRoot = h_client,
      .hObjectParent = h_parent,
      .hObjectNew = *h_new,
      .hClass = cls,
      .pAllocParms = (NvP64)(uintptr_t)params,
      .paramsSize = params_size,
   };

   if (nvkmd_nvrm_ioctl(ctl_fd, NV_ESC_RM_ALLOC, &p, sizeof(p)))
      return NV_ERR_GENERIC;

   if (p.status == NV_OK)
      *h_new = p.hObjectNew;

   return p.status;
}

uint32_t
nvkmd_nvrm_free(int ctl_fd, nvrm_handle h_client,
                nvrm_handle h_parent, nvrm_handle h_object)
{
   NVOS00_PARAMETERS p = {
      .hRoot = h_client,
      .hObjectParent = h_parent,
      .hObjectOld = h_object,
   };

   if (nvkmd_nvrm_ioctl(ctl_fd, NV_ESC_RM_FREE, &p, sizeof(p)))
      return NV_ERR_GENERIC;

   return p.status;
}

uint32_t
nvkmd_nvrm_control(int ctl_fd, nvrm_handle h_client, nvrm_handle h_object,
                   uint32_t cmd, void *params, uint32_t params_size)
{
   NVOS54_PARAMETERS p = {
      .hClient = h_client,
      .hObject = h_object,
      .cmd = cmd,
      .params = (NvP64)(uintptr_t)params,
      .paramsSize = params_size,
   };

   if (nvkmd_nvrm_ioctl(ctl_fd, NV_ESC_RM_CONTROL, &p, sizeof(p)))
      return NV_ERR_GENERIC;

   return p.status;
}

const char *
nvkmd_nvrm_status_str(uint32_t status)
{
#undef NV_STATUS_CODE
#define NV_STATUS_CODE(name, code, string) case code: return #name;
   switch (status) {
#include "nvstatuscodes.h"
   default: return "NV_ERR_<unknown>";
   }
#undef NV_STATUS_CODE
}
