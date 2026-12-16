#pragma once
#include <cstddef>
using portMUX_TYPE=int;
constexpr int portMUX_INITIALIZER_UNLOCKED=0,pdTRUE=1,pdPASS=1,portMAX_DELAY=-1;
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
