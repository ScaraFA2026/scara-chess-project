# PCB test implementation notes

All component tests require physical validation; host tests and compilation do not prove wiring.

## Rotary encoder

PB6/PB7 remain assigned to TIM4 in CubeMX. The PCB test reads their input levels
without starting TIM4. Pull-ups were added for the direct-wired mechanical contacts.
A 1 ms SysTick sampler decodes complete quadrature cycles; reverse edges cancel
contact bounce and invalid two-bit jumps discard the partial cycle. Main-loop
polling at 20 ms alone can miss edges. No printing occurs in the interrupt.
The PEC11R-4220F-S0024 has 24 detents and 24 pulses; one full cycle is one count.
If wiring reverses A and B, the direction labels reverse.
The push switch uses 20 ms software debounce.

Reference: https://www.bourns.com/docs/product-datasheets/pec11r.pdf

This replaces the unfiltered TIM4 counting approach only inside PCB_TESTS.
The application's timer configuration is retained.
