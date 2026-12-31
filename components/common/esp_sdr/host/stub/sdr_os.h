/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once
#include "../../../../tower/enb/host/stub/sdr_os.h"
typedef int sdr_mutex_t;
#define SDR_MUTEX_DEFINE(name) sdr_mutex_t name
#define sdr_mutex_lock(m) ((void)(m))
#define sdr_mutex_unlock(m) ((void)(m))
