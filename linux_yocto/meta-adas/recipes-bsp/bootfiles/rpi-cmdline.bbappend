# Kernel log is NOT mirrored to the SPI LCD any more (console=tty1 removed):
# drawing console text over the 32 MHz SPI bus held the kernel back during boot.
# The LCD stays blank until the HMI starts; logs remain on serial0 / journalctl.
CMDLINE:append = " consoleblank=0 vt.global_cursor_default=0"
