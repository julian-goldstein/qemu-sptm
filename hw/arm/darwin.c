#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "cpu.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "exec/memattrs.h"
#include "qemu/module.h"
#include "qemu/option.h"
#include "qemu/config-file.h"
#include "cpregs.h"
#include "hw/arm/exynos4210.h"
#include "system/system.h"
#include "hw/core/sysbus.h"
#include "hw/core/platform-bus.h"
#include "xnu/boot/xnuboot.h"
#include "xnu/apple_dtree.h"
#include "xnu/apple_regs.h"
#include "hw/arm/apple_amcc.h"
#include "xnu/patch.h"
#include "xnu/macho.h"
#include "hw/intc/apple_aic.h"
#include "hw/intc/arm_gicv3_common.h"
#include "hw/char/pl011.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "qobject/qlist.h"
#include "target/arm/cpu.h"
#include "target/arm/gtimer.h"
#include "hw/arm/bsa.h"
#include "hw/pci-host/gpex.h"
#include "hw/pci/pci.h"
#include "hw/usb/usb.h"
#include "hw/usb/hcd-xhci-pci.h"
#include "hw/misc/pvpanic.h"
#include "system/block-backend.h"
#include "system/blockdev.h"

// Apple's virtual platform ("vmapple", what Virtualization.framework exposes
// and what vphone600ap/ vresearch101ap kernels are built for) uses a GICv3
// and PL011 in place of the AIC and Samsung UART.
#define VIRT_NUM_SPIS            256

// Physical layout of the virtual platform. These match Qemu's vmapple machine
// and the "reg" properties in the vphone600ap device tree (arm-io sits at
// 0x10000000). The backdoor block interface is not in the device tree at all;
// AppleVirtualPlatform.kext hardcodes its address.
#define VIRT_CONFIG_BASE         0x00400000
#define VIRT_CONFIG_SIZE         0x00100000
#define VIRT_RTC_BASE            0x20050000
#define VIRT_GPIO_BASE           0x20060000
#define VIRT_PVPANIC_BASE        0x20070000
#define VIRT_BDOOR_BASE          0x30000000
#define VIRT_GFX_BASE            0x30200000
#define VIRT_IOSFC_BASE          0x30210000
#define VIRT_AES1_BASE           0x30220000
#define VIRT_AES2_BASE           0x30230000
#define VIRT_PCIE_ECAM_BASE      0x40000000
#define VIRT_PCIE_ECAM_SIZE      0x10000000
#define VIRT_PCIE_MMIO_BASE      0x50000000
#define VIRT_PCIE_MMIO_SIZE      0x1fff0000

// SPI numbers (the device tree stores these + 32)
#define VIRT_IRQ_RTC             0x02
#define VIRT_IRQ_GPIO            0x05
#define VIRT_IRQ_IOSFC           0x10
#define VIRT_IRQ_GFX             0x11
#define VIRT_IRQ_AES             0x12
#define VIRT_IRQ_PCIE            0x20
#define VIRT_PCIE_NUM_IRQS       16
#define VIRT_IRQ_V2M             0x80
#define VIRT_V2M_NUM_IRQS        64

// See device tree specification section 2.3.8: ranges
#define IO_RANGE_BASE_OFFSET     1

// Apple hardcodes this in the Samsung serial driver kext
#define EXPECTED_UART_FIFO_DEPTH 0x10

#define EXPECTED_FIRMWARE_NAME   "qemu-sptm"

static char *g_default_args = (char*)"debug=0x8 kextlog=0xffff cpus=1 rd=md0 serial=7 -v -noprogress keepsyms=1 wdt=-1 -enable_kprintf_spam wlan-olyhal-abort";

#define CPACR_ENABLE_FPU         (( BIT(20) | BIT(21) ))
#define CPTR_ENABLE_FPU          (( BIT(20) | BIT(21) ))

#define TYPE_DARWIN_MACHINE MACHINE_TYPE_NAME("darwin")
OBJECT_DECLARE_SIMPLE_TYPE(DarwinState, DARWIN_MACHINE)

#define IRQ_QEMUPORT_(d)            ((d))
#define TUNNEL_UART_NAME            "qemuport"
#define NUM_TUNNEL_DEVICES          4

#define DARWIN_MACHINE_NUM_IRQS     NUM_TUNNEL_DEVICES

struct DarwinState {
    MachineState           parent_obj;
    ARMCPU                *cpu;
    AMCCState             *amcc;
    DeviceState           *aic;
    DeviceState           *gic;
    bool                   is_virt;
    struct xnu_boot_info   bootinfo;
    qemu_irq               irqs[DARWIN_MACHINE_NUM_IRQS];
};

MACHINE_CLASS_ARG(bootkc);
MACHINE_CLASS_ARG(args);
MACHINE_CLASS_ARG(dtree);
MACHINE_CLASS_ARG(sptm);
MACHINE_CLASS_ARG(txm);
MACHINE_CLASS_ARG(tc);
MACHINE_CLASS_ARG(ramdisk);

static void alloc_zeroed(const char *name, hwaddr pa, size_t len) {
    if (0 == len) {
        fprintf(stderr, "error: alloc_ram called with len=0 for region %s\n", name);
        exit(1);
    }
    MemoryRegion *ram_main = get_system_memory();
    MemoryRegion *ram_subreg = g_new(MemoryRegion, 1);
    memory_region_init_ram(ram_subreg, NULL, name, len, &error_fatal);
    memory_region_add_subregion(ram_main, pa, ram_subreg);
    address_space_set(&address_space_memory, pa, 0, len, MEMTXATTRS_UNSPECIFIED);
}

static void do_darwin_reset(void *state) {
    DarwinState *s = DARWIN_MACHINE((MachineState *)state);
    ARMCPU *cpu = s->cpu;
    CPUState *cs = CPU(cpu);
    CPUARMState *env = &cpu->env;

    cpu_reset(cs);

    assert((s->is_virt ? 1 : 2) == arm_highest_el(env));
    env->xregs[0] = s->bootinfo.init_x0;
    env->pc = s->bootinfo.init_pc;

    // SPTM needs fpu enabled:
    env->cp15.cpacr_el1 |= CPACR_ENABLE_FPU;
    if (!s->is_virt) env->cp15.cptr_el[2] |= CPTR_ENABLE_FPU;
    arm_rebuild_hflags(env);
}

static mmap_file_t check_and_open(const char *path, const char *errmsg) {
    int fd;
    struct stat stats;
    void *mapping;

    if (!path) goto fail;

    fd = open(path, O_RDONLY | O_BINARY);
    if (fd < 0) goto fail;

    fstat(fd, &stats);
    mapping = mmap(NULL, stats.st_size, PROT_READ | PROT_WRITE, MAP_PRIVATE, fd, 0);
    if (MAP_FAILED == mapping) goto fail;

    if (is_im4p(mapping)) {
        fprintf(stderr, "error: %s is an im4p, you need to unwrap it (eg. ipsw img4 im4p extract)\n", path);
        goto fail;
    }

    return (mmap_file_t){
        .buf = mapping,
        .len = stats.st_size,
    };

fail:
    fprintf(stderr, "%s\n", errmsg);
    exit(1);
}

static void init_cpu_impl(struct dtree_node *dt_root) {
    struct dtree_node *cpu0 = adt_find_node(dt_root, "cpus/cpu0");
    struct adt_io_reg *cpu_impl = adt_get_prop_val(cpu0, "cpu-impl-reg");
    struct adt_io_reg *cpm_impl = adt_get_prop_val(cpu0, "cpm-impl-reg");
    if (!cpu_impl || !cpm_impl) return;
    alloc_zeroed("cpu_reg_impl", cpu_impl[0].base, cpu_impl[0].len);
    alloc_zeroed("cpm_reg_impl", cpm_impl[0].base, cpm_impl[0].len);
}

static u32 armio_get_irqnum(struct dtree_node *node) {
    u32 *irqnum = adt_get_prop_val(node, "interrupts");
    if (!irqnum) {
        fprintf(stderr, "missing interrupts property for device\n");
        exit(1);
    }
    return irqnum[0];
}

static void init_uart(struct dtree_node *uart, uint64_t iobase, Chardev *cdev, qemu_irq irq) {
    struct adt_io_reg *uart_reg = adt_get_prop_val(uart, "reg");
    exynos4210_uart_create(uart_reg[0].base + iobase, EXPECTED_UART_FIFO_DEPTH, 0, cdev, irq);
}

static void init_pl011(struct dtree_node *uart, uint64_t iobase, Chardev *cdev, qemu_irq irq) {
    struct adt_io_reg *uart_reg = adt_get_prop_val(uart, "reg");
    DeviceState *dev = qdev_new(TYPE_PL011);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    qdev_prop_set_chr(dev, "chardev", cdev);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, uart_reg[0].base + iobase);
    if (irq) sysbus_connect_irq(sbd, 0, irq);
}

// Must be called after the CPU is realized
static DeviceState *init_gicv3(struct dtree_node *gic_node, uint64_t iobase, DeviceState *cpudev) {
    struct adt_io_reg *gic_reg = adt_get_prop_val(gic_node, "reg");
    DeviceState *gic = qdev_new(gicv3_class_name());
    SysBusDevice *gicbus = SYS_BUS_DEVICE(gic);
    QList *redist_region_count = qlist_new();

    qdev_prop_set_uint32(gic, "revision", 3);
    qdev_prop_set_uint32(gic, "num-cpu", 1);
    qdev_prop_set_uint32(gic, "num-irq", VIRT_NUM_SPIS + GIC_INTERNAL);
    qlist_append_int(redist_region_count, 1);
    qdev_prop_set_array(gic, "redist-region-count", redist_region_count);

    sysbus_realize_and_unref(gicbus, &error_fatal);
    sysbus_mmio_map(gicbus, 0, gic_reg[0].base + iobase); // distributor
    sysbus_mmio_map(gicbus, 1, gic_reg[1].base + iobase); // redistributors

    // PPIs come after the SPIs in the GIC's input numbering
#define PPI(n) qdev_get_gpio_in(gic, VIRT_NUM_SPIS + ((n)))
    qdev_connect_gpio_out(cpudev, GTIMER_VIRT, PPI(ARCH_TIMER_VIRT_IRQ));
    qdev_connect_gpio_out(cpudev, GTIMER_PHYS, PPI(ARCH_TIMER_NS_EL1_IRQ));
#undef PPI

    sysbus_connect_irq(gicbus, 0, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
    sysbus_connect_irq(gicbus, 1, qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));

    // Third "reg" entry is the GICv2m MSI frame PCIe devices use (msi-frame-index)
    if (adt_get_prop_len(gic_node, "reg") >= 3 * sizeof(struct adt_io_reg)) {
        DeviceState *v2m = qdev_new("arm-gicv2m");
        qdev_prop_set_uint32(v2m, "base-spi", VIRT_IRQ_V2M);
        qdev_prop_set_bit(v2m, "apple-typer-valid", true);
        qdev_prop_set_uint32(v2m, "num-spi", VIRT_V2M_NUM_IRQS);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(v2m), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(v2m), 0, gic_reg[2].base + iobase);
        for (int i = 0; i < VIRT_V2M_NUM_IRQS; i++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(v2m), i, qdev_get_gpio_in(gic, VIRT_IRQ_V2M + i));
        }
    }
    return gic;
}

// The rest of the virtual platform: everything here is an existing Qemu
// device model, wired up the same way hw/vmapple/vmapple.c does it.
static void init_virt_devices(DeviceState *gic, uint64_t ram_size) {
    MemoryRegion *sysmem = get_system_memory();

    if (!object_class_by_name("vmapple-bdif")) {
        fprintf(stderr, "warning: Qemu was built without the vmapple devices; the virtual platform will not get far.\n"
                        "Configure with --with-devices-aarch64=vphone (and without --disable-pvg).\n");
        return;
    }
#define SPI(n) qdev_get_gpio_in(gic, ((n)))

    // Backdoor block interface: how the kernel reaches the "aux" (nvram) and
    // root disks before any real storage driver is up.
    DriveInfo *di_aux = drive_get(IF_PFLASH, 0, 0);
    DriveInfo *di_root = drive_get(IF_PFLASH, 0, 1);
    if (di_aux && di_root) {
        DeviceState *bdif = qdev_new("vmapple-bdif");
        qdev_prop_set_drive(bdif, "aux", blk_by_legacy_dinfo(di_aux));
        qdev_prop_set_drive(bdif, "root", blk_by_legacy_dinfo(di_root));
        sysbus_mmio_map(SYS_BUS_DEVICE(bdif), 0, VIRT_BDOOR_BASE);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(bdif), &error_fatal);
    } else {
        fprintf(stderr, "warning: no aux/ root pflash drives, not creating the backdoor block device\n");
    }

    // Configuration region the hypervisor shares with the guest. The vmapple
    // device model only covers the first 64K; newer guests also write to the
    // end of a 1M window, so back the rest with plain RAM.
    alloc_zeroed("virt-config-pad", VIRT_CONFIG_BASE, VIRT_CONFIG_SIZE);
    DeviceState *cfg = qdev_new("vmapple-cfg");
    qdev_prop_set_uint32(cfg, "nr-cpus", 1);
    qdev_prop_set_uint64(cfg, "ecid", 0x1234);
    qdev_prop_set_uint64(cfg, "ram-size", ram_size);
    qdev_prop_set_uint32(cfg, "rnd", 0x41414141);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(cfg), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(cfg), 0, VIRT_CONFIG_BASE, 1);

    SysBusDevice *pvpanic = SYS_BUS_DEVICE(qdev_new(TYPE_PVPANIC_MMIO_DEVICE));
    sysbus_mmio_map(pvpanic, 0, VIRT_PVPANIC_BASE);
    sysbus_realize_and_unref(pvpanic, &error_fatal);

    sysbus_create_simple("pl031", VIRT_RTC_BASE, SPI(VIRT_IRQ_RTC));

    DeviceState *pl061 = qdev_new("pl061");
    qdev_prop_set_uint8(pl061, "pullups", 0);
    qdev_prop_set_uint8(pl061, "pulldowns", 0xff);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(pl061), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(pl061), 0, VIRT_GPIO_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(pl061), 0, SPI(VIRT_IRQ_GPIO));

    SysBusDevice *aes = SYS_BUS_DEVICE(qdev_new("apple-aes"));
    sysbus_mmio_map(aes, 0, VIRT_AES1_BASE);
    sysbus_mmio_map(aes, 1, VIRT_AES2_BASE);
    sysbus_connect_irq(aes, 0, SPI(VIRT_IRQ_AES));
    sysbus_realize_and_unref(aes, &error_fatal);

    // PCIe: virtio devices and USB input hang off this
    DeviceState *gpex = qdev_new(TYPE_GPEX_HOST);
    qdev_prop_set_uint32(gpex, "num-irqs", VIRT_PCIE_NUM_IRQS);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(gpex), &error_fatal);

    MemoryRegion *ecam_alias = g_new0(MemoryRegion, 1);
    memory_region_init_alias(ecam_alias, OBJECT(gpex), "pcie-ecam",
        sysbus_mmio_get_region(SYS_BUS_DEVICE(gpex), 0), 0, VIRT_PCIE_ECAM_SIZE);
    memory_region_add_subregion(sysmem, VIRT_PCIE_ECAM_BASE, ecam_alias);

    MemoryRegion *mmio_alias = g_new0(MemoryRegion, 1);
    memory_region_init_alias(mmio_alias, OBJECT(gpex), "pcie-mmio",
        sysbus_mmio_get_region(SYS_BUS_DEVICE(gpex), 1), VIRT_PCIE_MMIO_BASE, VIRT_PCIE_MMIO_SIZE);
    memory_region_add_subregion(sysmem, VIRT_PCIE_MMIO_BASE, mmio_alias);

    for (int i = 0; i < VIRT_PCIE_NUM_IRQS; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(gpex), i, SPI(VIRT_IRQ_PCIE + i));
        gpex_set_irq_num(GPEX_HOST(gpex), i, VIRT_IRQ_PCIE + i);
    }

    if (object_class_by_name("apple-gfx-mmio") && !getenv("DARWIN_NO_GFX")) {
        SysBusDevice *gfx = SYS_BUS_DEVICE(qdev_new("apple-gfx-mmio"));
        sysbus_mmio_map(gfx, 0, VIRT_GFX_BASE);
        sysbus_mmio_map(gfx, 1, VIRT_IOSFC_BASE);
        sysbus_connect_irq(gfx, 0, SPI(VIRT_IRQ_GFX));
        sysbus_connect_irq(gfx, 1, SPI(VIRT_IRQ_IOSFC));
        sysbus_realize_and_unref(gfx, &error_fatal);
    }
#undef SPI
}

static void init_sep(struct dtree_node *dt_root) {
    // This is a bare-bones sep InvalidateHmac config=1 implementation that ignores all register reads/ writes.
    // Since we fixup the device tree to have sio-hmac1-disable-mask = -1, InvalidateHmac is effectively disabled,
    // so long as we can read/ write the "registers" in the reg-block.
    struct dtree_node *sep = adt_find_node(dt_root, "arm-io/sep/iop-sep-nub/InvalidateHmac");
    if (!sep) return;
    struct adt_io_reg *sep_reg = adt_get_prop_val(sep, "reg-block");

    alloc_zeroed("sep", sep_reg[0].base, sep_reg[0].len);
}

static void setup_mte(Object *cpuobj, MachineState *machine, struct xnu_boot_info *info) {
    MemoryRegion *tag_sysmem = NULL;

    if (!object_property_find(cpuobj, "tag-memory")) {
        fprintf(stderr, "cpu missing tag-memory property; MTE can't be enabled\n");
        exit(1);
    }

    tag_sysmem = g_new(MemoryRegion, 1);
    memory_region_init(tag_sysmem, OBJECT(machine), "tag-memory", UINT64_MAX / 32);
    object_property_set_link(cpuobj, "tag-memory", OBJECT(tag_sysmem), &error_abort);

    MemoryRegion *tagram = g_new(MemoryRegion, 1);
    memory_region_init_ram(tagram, NULL, "mte_tags", info->dram_size / 32, &error_fatal);
    memory_region_add_subregion(tag_sysmem, info->dram_base / 32, tagram);
}

__attribute__((unused))
static int get_soc_gen(struct dtree_node *dt_root) {
    struct dtree_node *arm_io = adt_find_node(dt_root, "arm-io");
    assert(arm_io);
    const char *soc_gen_str = adt_get_prop_val(arm_io, "soc-generation");
    if (!soc_gen_str || 'H' != soc_gen_str[0]) return 0;
    int soc_gen = 0;
    sscanf(soc_gen_str, "H%d", &soc_gen);
    return soc_gen;
}

static void check_dtree(struct dtree_node *dt_root) {
    struct dtree_node *chosen = adt_find_node(dt_root, "chosen");
    assert(chosen);

    const char *fw_vers = adt_get_prop_val(chosen, "firmware-version");
    assert(fw_vers);

    if (0 != strcmp(fw_vers, EXPECTED_FIRMWARE_NAME)) {
        fprintf(stderr, "error: device tree firmware-version doesn't match %s, did you run dt_fixup on this device tree?\n", EXPECTED_FIRMWARE_NAME);
        exit(1);
    }
}

static void darwin_init(MachineState *ms) {
    DarwinState *s = DARWIN_MACHINE(ms);
    struct xnu_boot_info *info = &s->bootinfo;
    struct dtree_node *dt_root;

    if (!info->args) info->args = g_default_args;
    info->bootkc_f = check_and_open(info->bootkc, "error opening XNU kernel");
    info->dtree_f = check_and_open(info->dtree, "error opening device tree");
    info->tc_f = check_and_open(info->tc, "error opening trust cache");
    info->ramdisk_f = check_and_open(info->ramdisk, "error opening ramdisk");
    if (info->sptm) {
        info->sptm_f = check_and_open(info->sptm, "error opening SPTM");
        info->txm_f = check_and_open(info->txm, "error opening TXM");
    }
    dt_root = info->dtree_f.buf;

    check_dtree(dt_root);

    info->has_mte = kc_uses_mte(info->bootkc_f.buf);

    Object *cpuobj = object_new(ms->cpu_type);
    DeviceState *cpudev = DEVICE(cpuobj);
    ARMCPU *cpu = ARM_CPU(cpuobj);

    // The virtual platform's kernel and SPTM are built to run as a guest, at EL1
    s->is_virt = NULL != adt_find_node(dt_root, "arm-io/gic");

    cpu->has_el2 = !s->is_virt;
    cpu->has_el3 = false;

    // Disable CBAR because some MSRs conflict with Apple Si specific ones (see aarch64_a57_initfn)
    unset_feature(&cpu->env, ARM_FEATURE_CBAR);
    unset_feature(&cpu->env, ARM_FEATURE_CBAR_RO);
    unset_feature(&cpu->env, ARM_FEATURE_EL3);
    unset_feature(&cpu->env, ARM_FEATURE_PMU);

    // SPTM requires EL2, and non-SPTM XNU can run in either EL1 or EL2, so just always use EL2
    if (s->is_virt) {
        unset_feature(&cpu->env, ARM_FEATURE_EL2);
        // Guests talk to the hypervisor (PSCI and Apple's own calls) with HVC
        cpu->psci_conduit = QEMU_PSCI_CONDUIT_HVC;
    } else {
        set_feature(&cpu->env, ARM_FEATURE_EL2);
    }

    struct dtree_node *cpu_node = adt_find_node(dt_root, "cpus/cpu0");
    u32 dtree_frq = *(u32*)adt_get_prop_val(cpu_node, "clock-frequency");
    cpu->gt_cntfrq_hz = dtree_frq;

    struct dtree_node *chosen_node = adt_find_node(dt_root, "chosen");
    info->dram_base = *(u64*)adt_get_prop_val(chosen_node, "dram-base");
    info->dram_size = *(u64*)adt_get_prop_val(chosen_node, "dram-size");

    s->cpu = ARM_CPU(cpuobj);
    arm_load_xnu(s->cpu, ms, info);
    if (info->has_mte) setup_mte(cpuobj, MACHINE(s), info);

    struct dtree_node *amcc_node = adt_find_node(dt_root, "chosen/lock-regs/amcc");
    s->amcc = amcc_node ? (AMCCState*)amcc_create(amcc_node) : NULL;
    apple_regs_init(cpu, s->amcc, dt_root, info);

    struct dtree_node *arm_io = adt_find_node(dt_root, "arm-io");
    uint64_t *arm_io_ranges = adt_get_prop_val(arm_io, "ranges");
    uint64_t iobase = arm_io_ranges[IO_RANGE_BASE_OFFSET];
    assert(0 == arm_io_ranges[0]); // child bus phys addr must be zero

    if (!s->is_virt) s->aic = apple_aic_create(adt_find_node(dt_root, "arm-io/aic"), iobase);

    struct dtree_node *uart0 = adt_find_node(dt_root, "arm-io/uart0");
    if (!uart0) {
        fprintf(stderr, "error: no uart0 in device tree\n");
        exit(1);
    }
    if (s->is_virt) init_pl011(uart0, iobase, serial_hd(0), NULL);
    else init_uart(uart0, iobase, serial_hd(0), NULL);

    for (int i = 0; i < NUM_TUNNEL_DEVICES; i++) {
        char tunnel_devname[32];
        snprintf(tunnel_devname, sizeof(tunnel_devname), "arm-io/%s%d", TUNNEL_UART_NAME, i);
        struct dtree_node *port = adt_find_node(dt_root, tunnel_devname);
        if (port && !s->is_virt) {
            u32 irqnum = armio_get_irqnum(port);
            s->irqs[IRQ_QEMUPORT_(i)] = qdev_get_gpio_in(s->aic, irqnum);
            init_uart(port, iobase, serial_hd(1+i), s->irqs[IRQ_QEMUPORT_(i)]);
        }
    }

    init_sep(dt_root);
    init_cpu_impl(dt_root);

    // M4 (T8132) asserts SME's max VQ len is this many.
    // Specifically, rdsvl   x8, #0x1 must return 0x40.
    s->cpu->sme_vq.supported = 0x0b;

    qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);

    if (s->is_virt) {
        s->gic = init_gicv3(adt_find_node(dt_root, "arm-io/gic"), iobase, cpudev);
        init_virt_devices(s->gic, info->dram_size);
    } else {
        // On Apple Si, FIQ is hardwired to platform timer
        // Hardwire IRQ to the AIC
        qdev_connect_gpio_out(cpudev, GTIMER_HYPVIRT, qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        qdev_connect_gpio_out(s->aic, 0, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
    }

    qemu_register_reset(do_darwin_reset, s);
    munmap(info->bootkc_f.buf, info->bootkc_f.len);
    munmap(info->dtree_f.buf, info->dtree_f.len);
    munmap(info->tc_f.buf, info->tc_f.len);
    // NB: do NOT munmap ramdisk_f.buf — xnuboot_sptm now hands this mmap'd
    // buffer to a live guest-RAM subregion (memory_region_init_ram_ptr); the
    // guest reads/writes it for the lifetime of the machine.
    if (info->sptm) {
        munmap(info->sptm_f.buf, info->sptm_f.len);
        munmap(info->txm_f.buf, info->txm_f.len);
    }
}

static void darwin_machine_init(MachineClass *mc) {
    mc->desc = "Generic Apple Silicon Device";
    mc->init = darwin_init;
    mc->max_cpus = 1;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("max");
}

static void darwin_machine_class_init(ObjectClass *oc, const void *data) {
    MachineClass *mc = MACHINE_CLASS(oc);

    object_class_property_add_str(oc, "bootkc", bootkc_darwin_class_get, bootkc_darwin_class_set);
    object_class_property_add_str(oc, "args", args_darwin_class_get, args_darwin_class_set);
    object_class_property_add_str(oc, "dtree", dtree_darwin_class_get, dtree_darwin_class_set);
    object_class_property_add_str(oc, "sptm", sptm_darwin_class_get, sptm_darwin_class_set);
    object_class_property_add_str(oc, "txm", txm_darwin_class_get, txm_darwin_class_set);
    object_class_property_add_str(oc, "tc", tc_darwin_class_get, tc_darwin_class_set);
    object_class_property_add_str(oc, "ramdisk", ramdisk_darwin_class_get, ramdisk_darwin_class_set);

    darwin_machine_init(mc);
}

static const TypeInfo darwin_machine_typeinfo = {
    .name           =  TYPE_DARWIN_MACHINE,
    .parent         =  TYPE_MACHINE,
    .class_init     =  darwin_machine_class_init,
    .instance_size  =  sizeof(DarwinState),
    .abstract       =  false,
    .interfaces     =  arm_machine_interfaces,
};

static void darwin_register_types(void) {
    type_register_static(&darwin_machine_typeinfo);
}

type_init(darwin_register_types)
