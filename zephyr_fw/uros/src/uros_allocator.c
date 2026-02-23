#include "uros_allocator.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/sys_heap.h>
#include <zephyr/toolchain.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <string.h>

LOG_MODULE_REGISTER(uros_allocator, LOG_LEVEL_INF);

static uint8_t uros_heap_buf[CONFIG_UROS_PSRAM_HEAP_SIZE] 
    __aligned(8) Z_GENERIC_SECTION(".ext_ram.bss");

static struct sys_heap uros_heap;
static K_MUTEX_DEFINE(uros_heap_mutex);

static int uros_allocator_sys_init(void)
{
    sys_heap_init(&uros_heap, uros_heap_buf, sizeof(uros_heap_buf));
    LOG_INF("uROS PSRAM heap ready: addr=%p size=%u B",
            (void *)uros_heap_buf, (uint32_t)sizeof(uros_heap_buf));
    return 0;
}

SYS_INIT(uros_allocator_sys_init, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);

static void *psram_alloc(size_t size, void *state)
{
    k_mutex_lock(&uros_heap_mutex, K_FOREVER);
    void *ptr = sys_heap_alloc(&uros_heap, size);
    k_mutex_unlock(&uros_heap_mutex);

    if (!ptr && size > 0) {
        LOG_ERR("psram_alloc(%zu) failed", size);
    }
    return ptr;
}

static void psram_free(void *ptr, void *state)
{
    if (ptr == NULL) {
        return;
    }
    k_mutex_lock(&uros_heap_mutex, K_FOREVER);
    sys_heap_free(&uros_heap, ptr);
    k_mutex_unlock(&uros_heap_mutex);
}

static void *psram_realloc(void *ptr, size_t size, void *state)
{
    if (size == 0) {
        psram_free(ptr, state);
        return NULL;
    }

    k_mutex_lock(&uros_heap_mutex, K_FOREVER);
    void *new_ptr = sys_heap_realloc(&uros_heap, ptr, size);
    k_mutex_unlock(&uros_heap_mutex);

    if (!new_ptr) {
        LOG_ERR("psram_realloc(%zu) failed", size);
    }
    return new_ptr;
}

static void *psram_zero_alloc(size_t num, size_t size, void *state)
{
    size_t total;
    if (__builtin_mul_overflow(num, size, &total)) {
        return NULL;
    }

    k_mutex_lock(&uros_heap_mutex, K_FOREVER);
    void *ptr = sys_heap_alloc(&uros_heap, total);
    k_mutex_unlock(&uros_heap_mutex);

    if (ptr) {
        memset(ptr, 0, total);
    } else if (total > 0) {
        LOG_ERR("psram_zero_alloc(%zu) failed", total);
    }
    return ptr;
}

rcl_allocator_t uros_get_psram_allocator(void)
{
    return (rcl_allocator_t){
        .allocate      = psram_alloc,
        .deallocate    = psram_free,
        .reallocate    = psram_realloc,
        .zero_allocate = psram_zero_alloc,
        .state         = NULL,
    };
}