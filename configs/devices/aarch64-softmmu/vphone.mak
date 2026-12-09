# Device configuration for booting Apple's virtual platform (vphone600ap/
# vresearch101ap kernels) on the darwin machine.
#
# Same as default.mak, but leaves the vmapple devices enabled: the virtual
# platform kernel uses the same paravirtualized devices as the vmapple machine
# (backdoor block interface, AES, paravirtualized graphics, virtio-blk).
#
# Needs ParavirtualizedGraphics (do not pass --disable-pvg):
#   ../configure --target-list=aarch64-softmmu --with-devices-aarch64=vphone

include ../arm-softmmu/default.mak
