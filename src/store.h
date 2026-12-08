/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef MC_STORE_H
#define MC_STORE_H
#include "mcfm.h"
#define MC_SECTOR 4096u
#if defined(BOARD_SMK37) && BOARD_SMK37
#define MC_STORE_A 0x9d000u
#define MC_STORE_B 0xa6000u
#define MC_STORE_OWNER 0xaf000u
#ifndef FELUCCA_DATA_FAMILY
#define FELUCCA_DATA_FAMILY "MC1"
#endif
#ifndef FELUCCA_DATA_UNTAGGED_OK
#define FELUCCA_DATA_UNTAGGED_OK 0
#endif
#else
#define MC_STORE_A 0x99000u
#define MC_STORE_B 0xa2000u
#endif
#define MC_STORE_BYTES (9u * MC_SECTOR)
#define MC_STORE_END (MC_STORE_B + MC_STORE_BYTES)
typedef struct {
    int (*read)(uint32_t,void *,unsigned);
    int (*erase)(uint32_t);
    int (*program)(uint32_t,const void *,unsigned);
} McStorage;
int mc_store_load(const McStorage *io,McProject *p,uint32_t *seq);
int mc_store_save(const McStorage *io,const McProject *p);
#if defined(BOARD_SMK37) && BOARD_SMK37
int mc_store_owner_check(const McStorage *io,int *cleared);
#endif
#endif
