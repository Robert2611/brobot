# PlatformIO script: combines bootloader, partitions and firmware to one file
# that can be flashed at address 0x0, e.g. with a browser.
Import("env")


def merge(source, target, env):
    images = []
    for address, path in env["FLASH_EXTRA_IMAGES"]:
        images += [address, '"%s"' % env.subst(path)]
    images += ["$ESP32_APP_OFFSET", '"%s"' % target[0].get_abspath()]
    return env.Execute(" ".join(
        ['"$PYTHONEXE"', '"$OBJCOPY"', "--chip", "esp32", "merge_bin",
         "-o", '"$BUILD_DIR/merged.bin"'] + images))


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge)
