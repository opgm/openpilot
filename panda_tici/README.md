# Tici Panda firmware

The DOS board firmware comes from StarPilot
`404ef33a969c05297d8068fdf49b2c70e23e6697`. Firmware builds use the C safety
rules from the same pinned opendbc submodule as standard Panda firmware.
The board license and third-party notices accompany this source.

Build the signed application and bootstub with SCons on a Linux build host:

```sh
scons panda_tici/board/obj/panda.bin.signed panda_tici/board/obj/bootstub.panda.bin
```

Debug builds use the development key from the upstream Panda submodule.
Tici builds include these targets automatically. The host checks the installed
application against the locally built signature and the source's packet hashes.
Firmware installation is a separate bench operation.
