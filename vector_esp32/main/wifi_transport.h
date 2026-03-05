#pragma once

#include <stdbool.h>

void wifi_init_sta(void);
void wifi_wait_for_connection(void);
bool wifi_is_connected(void); 
