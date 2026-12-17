#ifndef NOUVEAU_DEVICE
#define NOUVEAU_DEVICE 1

#include "nouveau_private.h"
#include "nv_device_info.h"
#include "drm-uapi/nouveau_drm.h"
#include "util/simple_mtx.h"

#include <stddef.h>

struct _drmDevice;
struct hash_table;

#ifdef __cplusplus
extern "C" {
#endif

#define NOUVEAU_WS_DEVICE_KERNEL_RESERVATION_START (1ull << 39)

struct nouveau_ws_device {
   int fd;

   struct nv_device_info info;

   uint32_t max_push;

   simple_mtx_t bos_lock;
   struct hash_table *bos;

   bool has_vm_bind;

   uint32_t nouveau_version;
};

struct nouveau_ws_device *nouveau_ws_device_new(struct _drmDevice *drm_device);
void nouveau_ws_device_destroy(struct nouveau_ws_device *);

uint64_t nouveau_ws_device_vram_used(struct nouveau_ws_device *);
uint64_t nouveau_ws_device_timestamp(struct nouveau_ws_device *device);
bool nouveau_ws_device_has_tiled_bo(struct nouveau_ws_device *device);

/* Kernel-independent helpers, also used by non-nouveau NVKMD backends */

/* Fills sm, max_warps_per_mp, max_blocks_per_mp, mp_per_tpc and the shared
 * memory sizes from info->chipset.
 */
void nv_device_info_init_sm(struct nv_device_info *info);

const char *nv_device_name_for_chip(uint32_t dev_id,
                                    uint16_t subsystem_id,
                                    uint16_t subsystem_vendor_id);

#ifdef __cplusplus
}
#endif

#endif
