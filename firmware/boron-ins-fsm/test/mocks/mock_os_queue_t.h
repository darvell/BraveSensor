/* mock_os_queue_t.h - Mock implementation for os queue functions and classes
 *
 * Copyright (C) 2025 Brave Technology Coop. All rights reserved.
 */

#pragma once

#include "Particle.h"
#include <deque>
#include <stdint.h>
#include <string.h>
#include <vector>

typedef uint32_t system_tick_t;
typedef int os_result_t;

static std::deque<std::vector<uint8_t>> mockQueue;
static size_t mockQueueItemSize = 0;
static size_t mockQueueItemCount = 0;

int os_queue_create(os_queue_t* queue, size_t item_size, size_t item_count, void* reserved);
int os_queue_take(os_queue_t queue, void* item, system_tick_t delay, void* reserved);
int os_queue_put(os_queue_t queue, const void* item, system_tick_t delay, void* reserved);
os_result_t os_thread_yield(void);

int os_queue_create(os_queue_t* queue, size_t item_size, size_t item_count, void* reserved) {
    mockQueue.clear();
    mockQueueItemSize = item_size;
    mockQueueItemCount = item_count;
    return 0;
}

int os_queue_take(os_queue_t queue, void* item, system_tick_t delay, void* reserved) {
    if (mockQueue.empty() || item == nullptr) {
        return -1;
    }
    std::vector<uint8_t> value = mockQueue.front();
    mockQueue.pop_front();
    memcpy(item, value.data(), mockQueueItemSize);
    return 0;
}

int os_queue_put(os_queue_t queue, const void* item, system_tick_t delay, void* reserved) {
    if (item == nullptr || mockQueueItemSize == 0) {
        return -1;
    }
    if (mockQueueItemCount > 0 && mockQueue.size() >= mockQueueItemCount) {
        return -1;
    }
    const uint8_t* bytes = static_cast<const uint8_t*>(item);
    mockQueue.emplace_back(bytes, bytes + mockQueueItemSize);
    return 0;
}

os_result_t os_thread_yield(void) {
    return 0;
}