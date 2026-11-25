# Tici Panda source and licenses

The Tici board code originates at [StarPilot
404ef33a](https://github.com/StarPilotHQ/StarPilot/tree/404ef33a969c05297d8068fdf49b2c70e23e6697).
OPGM adapts the board to the safety interface in the pinned opendbc submodule.

Panda and opendbc's own code is MIT licensed. See [Panda's license](LICENSE)
and the [opendbc license](../opendbc_repo/LICENSE).

Third-party files keep their original terms.

- Arm's Apache-2.0 CMSIS headers are `cmsis_compiler.h`, `cmsis_gcc.h`,
  `cmsis_version.h`, `core_cm4.h` and `mpu_armv7.h` in `board/stm32f4/inc`.
- STMicroelectronics' `board/stm32f4/inc/stm32f413xx.h` is Apache-2.0.
  [The vendor source](https://github.com/STMicroelectronics/cmsis-device-f4/blob/cdbad761857acedcdd07ece7939b4cb209ed826a/Include/stm32f413xx.h)
  carries that component's
  [license](https://github.com/STMicroelectronics/cmsis-device-f4/blob/cdbad761857acedcdd07ece7939b4cb209ed826a/LICENSE.md).
  [The comma.ai import](https://github.com/commaai/panda/commit/ceb088ac4eede0841ab9f65a783b824b2a33eb89)
  adds the FSMC interrupt declaration. The Apache text for both vendors is
  [included here](LICENSES/Apache-2.0.txt).
- Android Open Source Project crypto code and six other STMicroelectronics
  STM32 device, HAL, startup and linker files carry BSD-3-Clause terms. Their
  [Android](LICENSES/BSD-3-Clause-AOSP.txt) and
  [STMicroelectronics](LICENSES/BSD-3-Clause-ST.txt) notices are reproduced
  here for source and binary distributions.
