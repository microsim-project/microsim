/* What nrfx asks of its environment, by its templates/nrfx_glue.h. */
#ifndef NRFX_GLUE_H__
#define NRFX_GLUE_H__

#include <lib/nrfx_atomic.h>
#include <lib/nrfx_coredep.h>
#include <soc/nrfx_irqs.h>

#define NRFX_ASSERT(expression) \
    do { if (!(expression)) { __BKPT(0); } } while (0)
#define NRFX_STATIC_ASSERT(expression) _Static_assert(expression, "")

#define NRFX_IRQ_PRIORITY_SET(irq, priority) NVIC_SetPriority(irq, priority)
#define NRFX_IRQ_ENABLE(irq) NVIC_EnableIRQ(irq)
#define NRFX_IRQ_IS_ENABLED(irq) (NVIC_GetEnableIRQ(irq) != 0)
#define NRFX_IRQ_DISABLE(irq) NVIC_DisableIRQ(irq)
#define NRFX_IRQ_PENDING_SET(irq) NVIC_SetPendingIRQ(irq)
#define NRFX_IRQ_PENDING_CLEAR(irq) NVIC_ClearPendingIRQ(irq)
#define NRFX_IRQ_IS_PENDING(irq) (NVIC_GetPendingIRQ(irq) != 0)

#define NRFX_CRITICAL_SECTION_ENTER() \
    { uint32_t primask = __get_PRIMASK(); __disable_irq();
#define NRFX_CRITICAL_SECTION_EXIT() \
    __set_PRIMASK(primask); }

#define NRFX_COREDEP_DELAY_DWT_BASED 0
#define NRFX_DELAY_US(us) nrfx_coredep_delay_us(us)

#define nrfx_atomic_t nrfx_atomic_u32_t
#define NRFX_ATOMIC_FETCH_STORE(data, value) nrfx_atomic_u32_fetch_store(data, value)
#define NRFX_ATOMIC_FETCH_OR(data, value) nrfx_atomic_u32_fetch_or(data, value)
#define NRFX_ATOMIC_FETCH_AND(data, value) nrfx_atomic_u32_fetch_and(data, value)
#define NRFX_ATOMIC_FETCH_XOR(data, value) nrfx_atomic_u32_fetch_xor(data, value)
#define NRFX_ATOMIC_FETCH_ADD(data, value) nrfx_atomic_u32_fetch_add(data, value)
#define NRFX_ATOMIC_FETCH_SUB(data, value) nrfx_atomic_u32_fetch_sub(data, value)
#define NRFX_ATOMIC_CAS(data, old, new) __sync_bool_compare_and_swap(data, old, new)
#define NRFX_CLZ(value) __builtin_clz(value)
#define NRFX_CTZ(value) __builtin_ctz(value)

#define NRFX_EVENT_READBACK_ENABLED 1

/* The nRF52840 has no cache of the data. */
#define NRFY_CACHE_WB(buffer, size)
#define NRFY_CACHE_INV(buffer, size)
#define NRFY_CACHE_WBINV(buffer, size)

#define NRFX_DPPI_CHANNELS_USED 0
#define NRFX_DPPI_GROUPS_USED 0
#define NRFX_PPI_CHANNELS_USED 0
#define NRFX_PPI_GROUPS_USED 0
#define NRFX_GPIOTE_CHANNELS_USED 0
#define NRFX_EGUS_USED 0
#define NRFX_TIMERS_USED 0

#endif
