// rvmodel_macros.h
// RVMODEL macro definitions for the QingKe V2A in Microsim's test bench, which prints and
// ends a program as that for Hazard3 does. Adapted from ../rp2350.
// Copyright (c) 2026, Harvey Mudd College
// SPDX-License-Identifier: Apache-2.0

#ifndef _RVMODEL_MACROS_H
#define _RVMODEL_MACROS_H

#define RVMODEL_DATA_SECTION

// STANDARD_SM_SUPPORTED is not defined: the core's mtvec and interrupts are its own, and it
// has no mtval. The programs then have no trap handler.

// The core has x0 to x15. UDB has no E, or its header would define this.
#define E_SUPPORTED

.EQU IO_BASE,        0xc0000000
.EQU IO_PRINT_CHAR,  0x000
.EQU IO_EXIT,        0x008

##### TERMINATION #####

#define RVMODEL_HALT_PASS  \
  li t0, IO_BASE          ;\
  sw x0, IO_EXIT(t0)      ;\
  self_loop_pass:         ;\
    j self_loop_pass      ;

#define RVMODEL_HALT_FAIL \
  li t0, IO_BASE          ;\
  li t1, 1                ;\
  sw t1, IO_EXIT(t0)      ;\
  self_loop_fail:         ;\
    j self_loop_fail      ;

##### IO #####

#define RVMODEL_IO_WRITE_STR(_R1, _R2, _R3, _STR_PTR) \
1:                           ;                        \
  lbu  _R1, 0(_STR_PTR)      ; /* Load byte */        \
  beqz _R1, 3f               ; /* Exit if null */     \
2:                           ;                        \
  li   _R2, IO_BASE          ;                        \
  sb   _R1, IO_PRINT_CHAR(_R2) ;                      \
  addi _STR_PTR, _STR_PTR, 1 ; /* Next char */        \
  j 1b                       ; /* Loop */             \
3:

#endif // _RVMODEL_MACROS_H
