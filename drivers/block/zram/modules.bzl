def register_modules(registry):
    registry.register(
        name = "drivers/block/zram/zram",
        out = "zram.ko",
        config = "CONFIG_ZRAM",
        srcs = [
            # do not sort
            "drivers/block/zram/zcomp.c",
            "drivers/block/zram/zram_drv.c",
            "drivers/block/zram/zcomp.h",
            "drivers/block/zram/zram_drv.h",
            "drivers/block/zram/zram_ioctl.h",
            "drivers/soc/qcom/qpace/qpace.h",
        ],
        conditional_srcs = {
            "CONFIG_ZRAM_BACKEND_LZO": {
                True: [
                    "drivers/block/zram/backend_lzorle.c",
                    "drivers/block/zram/backend_lzorle.h",
                    "drivers/block/zram/backend_lzo.c",
                    "drivers/block/zram/backend_lzo.h",
                ],
            },
            "CONFIG_ZRAM_BACKEND_LZ4": {
                True: [
                    "drivers/block/zram/backend_lz4.c",
                    "drivers/block/zram/backend_lz4.h",
                ],
            },
            "CONFIG_ZRAM_BACKEND_LZ4HC": {
                True: [
                    "drivers/block/zram/backend_lz4hc.c",
                    "drivers/block/zram/backend_lz4hc.h",
                ],
            },
            "CONFIG_ZRAM_BACKEND_ZSTD": {
                True: [
                    "drivers/block/zram/backend_zstd.c",
                    "drivers/block/zram/backend_zstd.h",
                ],
            },
            "CONFIG_ZRAM_BACKEND_DEFLATE": {
                True: [
                    "drivers/block/zram/backend_deflate.c",
                    "drivers/block/zram/backend_deflate.h",
                ],
            },
            "CONFIG_ZRAM_BACKEND_842": {
                True: [
                    "drivers/block/zram/backend_842.c",
                    "drivers/block/zram/backend_842.h",
                ],
            },
            "CONFIG_ZRAM_ANDROID_IOCTL": {
                True: [
                    "drivers/block/zram/zram_ioctl.c",
                ],
            },
        },
        deps = [
            # do not sort
            "drivers/soc/qcom/qpace/qpace_drv",
        ],
    )
