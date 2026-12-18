/*
 * Copyright © 2026
 * SPDX-License-Identifier: MIT
 */

#include "nvkmd_nvrm.h"

#include "nouveau_device.h"
#include "util/bitscan.h"
#include "util/cache_ops.h"
#include "util/os_misc.h"
#include "vk_log.h"

#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include <xf86drm.h>

/* Xlib (pulled in through the Vulkan headers) #defines Status, which the
 * RM headers use as a field name.
 */
#undef Status

#include "nvtypes.h"
#include "nvos.h"
#include "nvstatus.h"
#include "nv-ioctl.h"
#include "nv-ioctl-numbers.h"
#include "nvrm_version.h"
#include "class/cl0000.h"
#include "class/cl0080.h"
#include "class/cl2080.h"
#include "ctrl/ctrl0000/ctrl0000gpu.h"
#include "ctrl/ctrl0080/ctrl0080gpu.h"
#include "ctrl/ctrl2080/ctrl2080bus.h"
#include "ctrl/ctrl2080/ctrl2080fb.h"
#include "ctrl/ctrl2080/ctrl2080gpu.h"
#include "ctrl/ctrl2080/ctrl2080gr.h"
#include "ctrl/ctrl2080/ctrl2080mc.h"
#include "class/clc361.h"
#include "nv_escape.h"
#include "nv-unix-nvos-params-wrappers.h"

#include <sys/mman.h>

#define RM_ERR(log_obj, status, what)                                    \
   vk_errorf(log_obj, VK_ERROR_INITIALIZATION_FAILED,                    \
             "nvrm: %s failed: %s (0x%x)", what,                         \
             nvkmd_nvrm_status_str(status), status)

static bool
drm_device_is_nvidia_drm(const char *path)
{
   int fd = open(path, O_RDWR | O_CLOEXEC);
   if (fd < 0)
      return false;

   drmVersionPtr ver = drmGetVersion(fd);
   close(fd);
   if (ver == NULL)
      return false;

   const bool is_nvidia = ver->name_len == strlen("nvidia-drm") &&
                          strncmp(ver->name, "nvidia-drm", ver->name_len) == 0;
   drmFreeVersion(ver);

   return is_nvidia;
}

static VkResult
nvrm_check_version(int ctl_fd, struct vk_object_base *log_obj)
{
   nv_ioctl_rm_api_version_t ver = {
      .cmd = NV_RM_API_VERSION_CMD_STRICT,
   };
   STATIC_ASSERT(sizeof(NVRM_VERSION_STRING) <= sizeof(ver.versionString));
   strcpy(ver.versionString, NVRM_VERSION_STRING);

   if (nvkmd_nvrm_ioctl(ctl_fd, NV_ESC_CHECK_VERSION_STR,
                        &ver, sizeof(ver)) ||
       ver.reply != NV_RM_API_VERSION_REPLY_RECOGNIZED) {
      return vk_errorf(log_obj, VK_ERROR_INCOMPATIBLE_DRIVER,
                       "nvrm: NVK was built against RM %s, which does not "
                       "match the loaded nvidia.ko (see "
                       "/proc/driver/nvidia/version)",
                       NVRM_VERSION_STRING);
   }

   return VK_SUCCESS;
}

/* Finds the RM GPU matching the DRM device by PCI address. */
static bool
nvrm_find_card(int ctl_fd, const struct _drmDevice *drm_device,
               uint32_t *gpu_id_out, uint32_t *minor_out)
{
   nv_ioctl_card_info_t cards[NV_MAX_DEVICES];
   memset(cards, 0, sizeof(cards));

   if (nvkmd_nvrm_ioctl(ctl_fd, NV_ESC_CARD_INFO, cards, sizeof(cards)))
      return false;

   const drmPciBusInfoPtr bus = drm_device->businfo.pci;
   for (unsigned i = 0; i < NV_MAX_DEVICES; i++) {
      if (!cards[i].valid)
         continue;

      if (cards[i].pci_info.domain == bus->domain &&
          cards[i].pci_info.bus == bus->bus &&
          cards[i].pci_info.slot == bus->dev &&
          cards[i].pci_info.function == bus->func) {
         *gpu_id_out = cards[i].gpu_id;
         *minor_out = cards[i].minor_number;
         return true;
      }
   }

   return false;
}

static const char *
chipset_name(uint16_t chipset)
{
   switch (chipset) {
   case 0x162: return "TU102";
   case 0x164: return "TU104";
   case 0x166: return "TU106";
   case 0x167: return "TU117";
   case 0x168: return "TU116";
   case 0x170: return "GA100";
   case 0x172: return "GA102";
   case 0x173: return "GA103";
   case 0x174: return "GA104";
   case 0x176: return "GA106";
   case 0x177: return "GA107";
   case 0x180: return "GH100";
   case 0x192: return "AD102";
   case 0x193: return "AD103";
   case 0x194: return "AD104";
   case 0x196: return "AD106";
   case 0x197: return "AD107";
   default:    return NULL;
   }
}

/* Picks the newest class of each engine type from RM's class list.  RM only
 * lists classes the GPU supports, so the highest one is the native one.
 */
static void
nvrm_pick_classes(const NV0080_CTRL_GPU_GET_CLASSLIST_V2_PARAMS *cl,
                  struct nv_device_info *info)
{
   for (uint32_t i = 0; i < cl->numClasses; i++) {
      const uint32_t cls = cl->classList[i];
      if (cls > 0xffff || cls < 0x9000)
         continue;

      uint16_t *slot = NULL;
      switch (cls & 0xff) {
      case 0x97: slot = &info->cls_eng3d;   break;
      case 0xc0: slot = &info->cls_compute; break;
      case 0xb5: slot = &info->cls_copy;    break;
      case 0x6f: slot = &info->cls_gpfifo;  break;
      case 0x2d: slot = &info->cls_eng2d;   break;
      /* KEPLER_INLINE_TO_MEMORY_*, which NVK treats as M2MF.  Other
       * classes end in 0x40 too (e.g. AMPERE_SMC_MONITOR_SESSION).
       */
      case 0x40:
         if (cls == 0xa040 || cls == 0xa140 || cls == 0xcd40)
            slot = &info->cls_m2mf;
         break;
      default: break;
      }

      if (slot != NULL && cls > *slot)
         *slot = cls;
   }
}

static VkResult
nvrm_query_dev_info(struct nvkmd_nvrm_pdev *pdev,
                    const struct _drmDevice *drm_device,
                    struct vk_object_base *log_obj)
{
   struct nv_device_info *info = &pdev->base.dev_info;
   const int fd = pdev->ctl_fd;
   const nvrm_handle cl = pdev->h_client;
   uint32_t st;

   memset(info, 0, sizeof(*info));

   /* nvidia.ko only drives discrete GPUs on the platforms we care about */
   info->type = NV_DEVICE_TYPE_DIS;
   info->device_id = drm_device->deviceinfo.pci->device_id;
   info->pci.domain = drm_device->businfo.pci->domain;
   info->pci.bus = drm_device->businfo.pci->bus;
   info->pci.dev = drm_device->businfo.pci->dev;
   info->pci.func = drm_device->businfo.pci->func;
   info->pci.revision_id = drm_device->deviceinfo.pci->revision_id;

   NV2080_CTRL_MC_GET_ARCH_INFO_PARAMS arch = { 0 };
   st = nvkmd_nvrm_control(fd, cl, pdev->h_subdevice,
                           NV2080_CTRL_CMD_MC_GET_ARCH_INFO,
                           &arch, sizeof(arch));
   if (st != NV_OK)
      return RM_ERR(log_obj, st, "MC_GET_ARCH_INFO");

   /* RM's architecture/implementation split matches nouveau's chipset */
   info->chipset = arch.architecture | arch.implementation;

   const char *chip = chipset_name(info->chipset);
   if (chip != NULL)
      snprintf(info->chipset_name, sizeof(info->chipset_name), "%s", chip);
   else
      snprintf(info->chipset_name, sizeof(info->chipset_name),
               "NV%03X", info->chipset);

   NV2080_CTRL_GPU_GET_NAME_STRING_PARAMS name = {
      .gpuNameStringFlags = NV2080_CTRL_GPU_GET_NAME_STRING_FLAGS_TYPE_ASCII,
   };
   st = nvkmd_nvrm_control(fd, cl, pdev->h_subdevice,
                           NV2080_CTRL_CMD_GPU_GET_NAME_STRING,
                           &name, sizeof(name));
   if (st == NV_OK) {
      snprintf(info->device_name, sizeof(info->device_name), "%s",
               (const char *)name.gpuNameString.ascii);
   } else {
      const char *n = nv_device_name_for_chip(info->device_id, 0, 0);
      snprintf(info->device_name, sizeof(info->device_name), "%s",
               n ? n : info->chipset_name);
   }

   NV0080_CTRL_GPU_GET_CLASSLIST_V2_PARAMS *classes =
      calloc(1, sizeof(*classes));
   if (classes == NULL)
      return vk_error(log_obj, VK_ERROR_OUT_OF_HOST_MEMORY);
   st = nvkmd_nvrm_control(fd, cl, pdev->h_device,
                           NV0080_CTRL_CMD_GPU_GET_CLASSLIST_V2,
                           classes, sizeof(*classes));
   if (st == NV_OK)
      nvrm_pick_classes(classes, info);
   free(classes);
   if (st != NV_OK)
      return RM_ERR(log_obj, st, "GPU_GET_CLASSLIST_V2");

   NV2080_CTRL_GR_GET_GPC_MASK_PARAMS gpc_mask = { 0 };
   st = nvkmd_nvrm_control(fd, cl, pdev->h_subdevice,
                           NV2080_CTRL_CMD_GR_GET_GPC_MASK,
                           &gpc_mask, sizeof(gpc_mask));
   if (st != NV_OK)
      return RM_ERR(log_obj, st, "GR_GET_GPC_MASK");

   info->gpc_count = util_bitcount(gpc_mask.gpcMask);
   u_foreach_bit(gpc, gpc_mask.gpcMask) {
      NV2080_CTRL_GR_GET_TPC_MASK_PARAMS tpc_mask = { .gpcId = gpc };
      st = nvkmd_nvrm_control(fd, cl, pdev->h_subdevice,
                              NV2080_CTRL_CMD_GR_GET_TPC_MASK,
                              &tpc_mask, sizeof(tpc_mask));
      if (st != NV_OK)
         return RM_ERR(log_obj, st, "GR_GET_TPC_MASK");

      info->tpc_count += util_bitcount(tpc_mask.tpcMask);
   }

   NV2080_CTRL_FB_GET_INFO_V2_PARAMS fb = {
      .fbInfoListSize = 1,
      .fbInfoList[0].index = NV2080_CTRL_FB_INFO_INDEX_RAM_SIZE,
   };
   st = nvkmd_nvrm_control(fd, cl, pdev->h_subdevice,
                           NV2080_CTRL_CMD_FB_GET_INFO_V2, &fb, sizeof(fb));
   if (st != NV_OK)
      return RM_ERR(log_obj, st, "FB_GET_INFO_V2");

   /* Reported in KiB */
   info->vram_size_B = (uint64_t)fb.fbInfoList[0].data << 10;

   NV2080_CTRL_BUS_GET_PCI_BAR_INFO_PARAMS bars = { 0 };
   st = nvkmd_nvrm_control(fd, cl, pdev->h_subdevice,
                           NV2080_CTRL_CMD_BUS_GET_PCI_BAR_INFO,
                           &bars, sizeof(bars));
   /* BAR1 is the VRAM aperture */
   if (st == NV_OK && bars.pciBarCount > 1)
      info->bar_size_B = bars.pciBarInfo[1].barSizeBytes;

   /* TODO: transfer queues, video, zcull */
   info->has_transfer_queue = false;
   info->has_video = false;
   info->has_zcull_info = false;

   info->nc_atom_size_B = util_cache_granularity();

   nv_device_info_init_sm(info);

   return VK_SUCCESS;
}

VkResult
nvkmd_nvrm_pdev_get_usermode(struct nvkmd_nvrm_pdev *pdev,
                             struct vk_object_base *log_obj,
                             volatile uint32_t **usermode_out)
{
   VkResult result = VK_SUCCESS;

   simple_mtx_lock(&pdev->usermode_mutex);

   if (pdev->usermode != NULL)
      goto out;

   nvrm_handle h = nvkmd_nvrm_alloc_handle(pdev);
   uint32_t st = nvkmd_nvrm_alloc(pdev->ctl_fd, pdev->h_client,
                                  pdev->h_subdevice, &h, VOLTA_USERMODE_A,
                                  NULL, 0);
   if (st != NV_OK) {
      result = RM_ERR(log_obj, st, "alloc VOLTA_USERMODE_A");
      goto out;
   }

   /* BAR0 register page: must be mapped through the GPU node */
   char path[32];
   snprintf(path, sizeof(path), "/dev/nvidia%u", pdev->minor);
   int map_fd = open(path, O_RDWR | O_CLOEXEC);
   if (map_fd < 0) {
      nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client, pdev->h_subdevice, h);
      result = vk_errorf(log_obj, VK_ERROR_INITIALIZATION_FAILED,
                         "nvrm: failed to open %s: %m", path);
      goto out;
   }

   nv_ioctl_nvos33_parameters_with_fd p = {
      .params = {
         .hClient = pdev->h_client,
         .hDevice = pdev->h_subdevice,
         .hMemory = h,
         .offset = 0,
         .length = 0x10000,
      },
      .fd = map_fd,
   };
   if (nvkmd_nvrm_ioctl(pdev->ctl_fd, NV_ESC_RM_MAP_MEMORY, &p, sizeof(p)))
      p.params.status = NV_ERR_GENERIC;
   if (p.params.status != NV_OK) {
      close(map_fd);
      nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client, pdev->h_subdevice, h);
      result = RM_ERR(log_obj, p.params.status, "map VOLTA_USERMODE_A");
      goto out;
   }

   void *map = mmap(NULL, 0x10000, PROT_READ | PROT_WRITE, MAP_SHARED,
                    map_fd, 0);
   close(map_fd);
   if (map == MAP_FAILED) {
      nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client, pdev->h_subdevice, h);
      result = vk_errorf(log_obj, VK_ERROR_INITIALIZATION_FAILED,
                         "nvrm: mmap of usermode failed: %m");
      goto out;
   }

   pdev->h_usermode = h;
   pdev->usermode_cookie = (uint64_t)(uintptr_t)p.params.pLinearAddress;
   pdev->usermode = map;

out:
   *usermode_out = pdev->usermode;
   simple_mtx_unlock(&pdev->usermode_mutex);
   return result;
}

static void
nvrm_pdev_close(struct nvkmd_nvrm_pdev *pdev)
{
   if (pdev->usermode != NULL) {
      munmap((void *)pdev->usermode, 0x10000);
      NVOS34_PARAMETERS u = {
         .hClient = pdev->h_client,
         .hDevice = pdev->h_subdevice,
         .hMemory = pdev->h_usermode,
         .pLinearAddress = (NvP64)(uintptr_t)pdev->usermode_cookie,
      };
      nvkmd_nvrm_ioctl(pdev->ctl_fd, NV_ESC_RM_UNMAP_MEMORY, &u, sizeof(u));
   }

   /* Freeing the client frees all its children */
   if (pdev->h_client)
      nvkmd_nvrm_free(pdev->ctl_fd, pdev->h_client, 0, pdev->h_client);

   if (pdev->primary_fd >= 0)
      close(pdev->primary_fd);
   if (pdev->render_fd >= 0)
      close(pdev->render_fd);
   if (pdev->dev_fd >= 0)
      close(pdev->dev_fd);
   if (pdev->ctl_fd >= 0)
      close(pdev->ctl_fd);
}

VkResult
nvkmd_nvrm_try_create_pdev(struct _drmDevice *drm_device,
                           struct vk_object_base *log_obj,
                           enum nvk_debug debug_flags,
                           struct nvkmd_pdev **pdev_out)
{
   VkResult result;
   uint32_t st;

   if (drm_device->bustype != DRM_BUS_PCI ||
       drm_device->deviceinfo.pci->vendor_id != NVIDIA_VENDOR_ID)
      return VK_ERROR_INCOMPATIBLE_DRIVER;

   if (!(drm_device->available_nodes & (1 << DRM_NODE_RENDER)))
      return VK_ERROR_INCOMPATIBLE_DRIVER;

   if (!drm_device_is_nvidia_drm(drm_device->nodes[DRM_NODE_RENDER]))
      return VK_ERROR_INCOMPATIBLE_DRIVER;

   struct nvkmd_nvrm_pdev *pdev = CALLOC_STRUCT(nvkmd_nvrm_pdev);
   if (pdev == NULL)
      return vk_error(log_obj, VK_ERROR_OUT_OF_HOST_MEMORY);

   pdev->ctl_fd = pdev->dev_fd = pdev->render_fd = pdev->primary_fd = -1;
   simple_mtx_init(&pdev->usermode_mutex, mtx_plain);
   simple_mtx_init(&pdev->gem_mutex, mtx_plain);
   pdev->gem_refs = _mesa_hash_table_u64_create(NULL);
   if (pdev->gem_refs == NULL) {
      FREE(pdev);
      return vk_error(log_obj, VK_ERROR_OUT_OF_HOST_MEMORY);
   }

   pdev->ctl_fd = open("/dev/nvidiactl", O_RDWR | O_CLOEXEC);
   if (pdev->ctl_fd < 0) {
      result = vk_errorf(log_obj, VK_ERROR_INCOMPATIBLE_DRIVER,
                         "nvrm: failed to open /dev/nvidiactl: %m");
      goto fail;
   }

   result = nvrm_check_version(pdev->ctl_fd, log_obj);
   if (result != VK_SUCCESS)
      goto fail;

   if (!nvrm_find_card(pdev->ctl_fd, drm_device,
                       &pdev->gpu_id, &pdev->minor)) {
      result = vk_errorf(log_obj, VK_ERROR_INCOMPATIBLE_DRIVER,
                         "nvrm: no RM GPU matches %s",
                         drm_device->nodes[DRM_NODE_RENDER]);
      goto fail;
   }

   char dev_path[32];
   snprintf(dev_path, sizeof(dev_path), "/dev/nvidia%u", pdev->minor);
   pdev->dev_fd = open(dev_path, O_RDWR | O_CLOEXEC);
   if (pdev->dev_fd < 0) {
      result = vk_errorf(log_obj, VK_ERROR_INCOMPATIBLE_DRIVER,
                         "nvrm: failed to open %s: %m", dev_path);
      goto fail;
   }

   nv_ioctl_register_fd_t reg = { .ctl_fd = pdev->ctl_fd };
   if (nvkmd_nvrm_ioctl(pdev->dev_fd, NV_ESC_REGISTER_FD,
                        &reg, sizeof(reg))) {
      result = vk_errorf(log_obj, VK_ERROR_INITIALIZATION_FAILED,
                         "nvrm: NV_ESC_REGISTER_FD failed: %m");
      goto fail;
   }

   if (nvkmd_nvrm_ioctl(pdev->ctl_fd, NV_ESC_ATTACH_GPUS_TO_FD,
                        &pdev->gpu_id, sizeof(pdev->gpu_id))) {
      result = vk_errorf(log_obj, VK_ERROR_INITIALIZATION_FAILED,
                         "nvrm: NV_ESC_ATTACH_GPUS_TO_FD failed: %m");
      goto fail;
   }

   /* Client.  RM picks the handle. */
   st = nvkmd_nvrm_alloc(pdev->ctl_fd, 0, 0, &pdev->h_client,
                         NV01_ROOT_CLIENT, NULL, 0);
   if (st != NV_OK) {
      result = RM_ERR(log_obj, st, "alloc NV01_ROOT_CLIENT");
      goto fail;
   }

   NV0000_CTRL_GPU_GET_ID_INFO_V2_PARAMS id_info = {
      .gpuId = pdev->gpu_id,
   };
   st = nvkmd_nvrm_control(pdev->ctl_fd, pdev->h_client, pdev->h_client,
                           NV0000_CTRL_CMD_GPU_GET_ID_INFO_V2,
                           &id_info, sizeof(id_info));
   if (st != NV_OK) {
      result = RM_ERR(log_obj, st, "GPU_GET_ID_INFO_V2");
      goto fail;
   }

   NV0080_ALLOC_PARAMETERS dev_params = {
      .deviceId = id_info.deviceInstance,
      .hClientShare = pdev->h_client,
      .vaMode = NV_DEVICE_ALLOCATION_VAMODE_MULTIPLE_VASPACES,
   };
   pdev->h_device = nvkmd_nvrm_alloc_handle(pdev);
   st = nvkmd_nvrm_alloc(pdev->ctl_fd, pdev->h_client, pdev->h_client,
                         &pdev->h_device, NV01_DEVICE_0,
                         &dev_params, sizeof(dev_params));
   if (st != NV_OK) {
      pdev->h_device = 0;
      result = RM_ERR(log_obj, st, "alloc NV01_DEVICE_0");
      goto fail;
   }

   NV2080_ALLOC_PARAMETERS subdev_params = {
      .subDeviceId = id_info.subDeviceInstance,
   };
   pdev->h_subdevice = nvkmd_nvrm_alloc_handle(pdev);
   st = nvkmd_nvrm_alloc(pdev->ctl_fd, pdev->h_client, pdev->h_device,
                         &pdev->h_subdevice, NV20_SUBDEVICE_0,
                         &subdev_params, sizeof(subdev_params));
   if (st != NV_OK) {
      pdev->h_subdevice = 0;
      result = RM_ERR(log_obj, st, "alloc NV20_SUBDEVICE_0");
      goto fail;
   }

   result = nvrm_query_dev_info(pdev, drm_device, log_obj);
   if (result != VK_SUCCESS)
      goto fail;

   pdev->base.ops = &nvkmd_nvrm_pdev_ops;
   pdev->base.debug_flags = debug_flags;
   NV2080_CTRL_FB_GET_SEMAPHORE_SURFACE_LAYOUT_PARAMS ss = { 0 };
   if (nvkmd_nvrm_control(pdev->ctl_fd, pdev->h_client, pdev->h_subdevice,
                          NV2080_CTRL_CMD_FB_GET_SEMAPHORE_SURFACE_LAYOUT,
                          &ss, sizeof(ss)) == NV_OK) {
      pdev->semsurf_supported = true;
      pdev->semsurf_64bit = ss.caps &
         NV2080_CTRL_FB_GET_SEMAPHORE_SURFACE_LAYOUT_CAPS_64BIT_SEMAPHORES_SUPPORTED;
      pdev->semsurf_max_submitted_offset = ss.maxSubmittedSemaphoreValueOffset;
   }

   pdev->base.kmd_info = (struct nvkmd_info) {
      .has_dma_buf = true,
      .has_get_vram_used = false,
      .has_alloc_tiled = true,
      .has_map_fixed = true,
      .has_overmap = true,
      .has_compression = false,
   };

   /* Like nouveau, binds may be 4K-granular.  VRAM is still allocated with
    * 64K pages and mapped with 64K PTEs whenever a bind is 64K-aligned.
    */
   pdev->base.bind_align_B = 64 * 1024;

   struct stat st_buf;
   if (stat(drm_device->nodes[DRM_NODE_RENDER], &st_buf) == 0)
      pdev->base.drm.render_dev = st_buf.st_rdev;
   if ((drm_device->available_nodes & (1 << DRM_NODE_PRIMARY)) &&
       stat(drm_device->nodes[DRM_NODE_PRIMARY], &st_buf) == 0)
      pdev->base.drm.primary_dev = st_buf.st_rdev;

   /* nvidia-drm supports (timeline) syncobjs on its render node */
   pdev->render_fd = open(drm_device->nodes[DRM_NODE_RENDER],
                          O_RDWR | O_CLOEXEC);
   if (pdev->render_fd < 0) {
      result = vk_errorf(log_obj, VK_ERROR_INITIALIZATION_FAILED,
                         "nvrm: failed to open %s: %m",
                         drm_device->nodes[DRM_NODE_RENDER]);
      goto fail;
   }
   pdev->syncobj_sync_type = vk_drm_syncobj_get_type(pdev->render_fd);
   pdev->sync_types[0] = &pdev->syncobj_sync_type;
   pdev->sync_types[1] = NULL;
   pdev->base.sync_types = pdev->sync_types;

   *pdev_out = &pdev->base;

   return VK_SUCCESS;

fail:
   nvrm_pdev_close(pdev);
   _mesa_hash_table_u64_destroy(pdev->gem_refs);
   FREE(pdev);
   return result;
}

static void
nvkmd_nvrm_pdev_destroy(struct nvkmd_pdev *_pdev)
{
   struct nvkmd_nvrm_pdev *pdev = nvkmd_nvrm_pdev(_pdev);

   nvrm_pdev_close(pdev);
   _mesa_hash_table_u64_destroy(pdev->gem_refs);
   FREE(pdev);
}

void
nvkmd_nvrm_pdev_gem_ref(struct nvkmd_nvrm_pdev *pdev, uint32_t handle)
{
   simple_mtx_lock(&pdev->gem_mutex);
   uintptr_t cnt =
      (uintptr_t)_mesa_hash_table_u64_search(pdev->gem_refs, handle);
   _mesa_hash_table_u64_insert(pdev->gem_refs, handle, (void *)(cnt + 1));
   simple_mtx_unlock(&pdev->gem_mutex);
}

/* PRIME import plus a reference, atomically with respect to unref closing
 * the same handle.
 */
int
nvkmd_nvrm_pdev_gem_prime_import(struct nvkmd_nvrm_pdev *pdev,
                                 int dma_buf_fd, uint32_t *handle_out)
{
   simple_mtx_lock(&pdev->gem_mutex);
   int ret = drmPrimeFDToHandle(pdev->render_fd, dma_buf_fd, handle_out);
   if (ret == 0) {
      uintptr_t cnt = (uintptr_t)
         _mesa_hash_table_u64_search(pdev->gem_refs, *handle_out);
      _mesa_hash_table_u64_insert(pdev->gem_refs, *handle_out,
                                  (void *)(cnt + 1));
   }
   simple_mtx_unlock(&pdev->gem_mutex);
   return ret;
}

void
nvkmd_nvrm_pdev_gem_unref(struct nvkmd_nvrm_pdev *pdev, uint32_t handle)
{
   simple_mtx_lock(&pdev->gem_mutex);
   uintptr_t cnt =
      (uintptr_t)_mesa_hash_table_u64_search(pdev->gem_refs, handle);
   assert(cnt > 0);
   if (cnt > 1) {
      _mesa_hash_table_u64_insert(pdev->gem_refs, handle, (void *)(cnt - 1));
   } else {
      _mesa_hash_table_u64_remove(pdev->gem_refs, handle);
      drmCloseBufferHandle(pdev->render_fd, handle);
   }
   simple_mtx_unlock(&pdev->gem_mutex);
}

static uint64_t
nvkmd_nvrm_pdev_get_vram_used(struct nvkmd_pdev *pdev)
{
   return 0;
}

static int
nvkmd_nvrm_pdev_get_drm_primary_fd(struct nvkmd_nvrm_pdev *pdev)
{
   if (pdev->primary_fd >= 0)
      return pdev->primary_fd;

   if (pdev->base.drm.primary_dev == 0)
      return -1;

   drmDevicePtr drm_device = NULL;
   if (drmGetDeviceFromDevId(pdev->base.drm.primary_dev, 0, &drm_device))
      return -1;

   pdev->primary_fd = open(drm_device->nodes[DRM_NODE_PRIMARY],
                           O_RDWR | O_CLOEXEC);
   drmFreeDevice(&drm_device);

   return pdev->primary_fd;
}

static int
nvkmd_nvrm_pdev_get_drm_primary_fd_op(struct nvkmd_pdev *pdev)
{
   return nvkmd_nvrm_pdev_get_drm_primary_fd(nvkmd_nvrm_pdev(pdev));
}

const struct nvkmd_pdev_ops nvkmd_nvrm_pdev_ops = {
   .destroy = nvkmd_nvrm_pdev_destroy,
   .get_vram_used = nvkmd_nvrm_pdev_get_vram_used,
   .get_drm_primary_fd = nvkmd_nvrm_pdev_get_drm_primary_fd_op,
   .create_dev = nvkmd_nvrm_create_dev,
};
