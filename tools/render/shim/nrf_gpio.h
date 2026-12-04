#pragma once
#define NRF_GPIO_PIN_PULLUP 0
#define NRF_GPIO_PIN_SENSE_LOW 0
inline void nrf_gpio_cfg_sense_input(int, int, int) {}
