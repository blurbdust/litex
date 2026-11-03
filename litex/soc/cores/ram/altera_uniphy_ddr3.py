#
# This file is part of LiteX.
#
# Copyright (c) 2026 blurbdust <blurbdust@gmail.com>
# SPDX-License-Identifier: BSD-2-Clause

from math import log2

from migen import *
from migen.genlib.cdc import MultiReg

from litex.gen import *

from litex.soc.interconnect.csr import *
from litex.soc.interconnect.avalon import AvalonMMInterface, Wishbone2AvalonMM

from litex.soc.integration.soc import SoCRegion

# Helpers ------------------------------------------------------------------------------------------

def uniphy_device_family(device):
    # Only Stratix V for now: Arria V and Cyclone V use the same IP, but with a hard memory
    # controller option and other rate/frequency limits that have not been validated.
    if device.upper().startswith("5SG"):
        return "Stratix V"
    raise ValueError("Altera UniPHY DDR3 is only supported on Stratix V devices (not {}).".format(device))

def uniphy_tcl_value(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, float):
        return "{:.1f}".format(value) if value == int(value) else "{:g}".format(value)
    return str(value)

# Altera UniPHY DDR3 -------------------------------------------------------------------------------

class AlteraUniPHYDDR3(LiteXModule):
    """Altera UniPHY DDR3 SDRAM controller (altera_mem_if_ddr3_emif).

    Intel's DDR3 soft controller and UniPHY PHY (calibrated by its Nios II sequencer), generated at
    build time from parameters with Platform Designer (qsys-script/qsys-generate, Quartus Prime
    Standard) and exposed as an Avalon-MM slave: `bus`.

    The controller provides its own clock: `bus` is synchronous to its AFI clock, exposed as the
    `clock_domain` clock domain (mem_clk_freq/4 at quarter rate, mem_clk_freq/2 at half rate).
    Each `bus` word holds 2x(rate ratio) memory beats, the controller holds waitrequest until
    calibration is done and `bus` supports bursts of up to `max_burstcount` words.

    `config` holds the memory device and board parameters of the IP, as named by Platform Designer
    (MEM_COL_ADDR_WIDTH, MEM_TCL, MEM_TRCD_NS, MEM_VOLTAGE...); they override the defaults below.
    Interface widths are derived from the pads.

    With `ecc`, the pads have 8 more DQ bits per 64 (72-bit interface): the controller writes and
    checks the ECC byte lane and corrects single-bit errors. With `with_ctrl`, the controller's own
    CSR port (ECC control and error counters) is exposed as `ctrl` (Avalon-MM, 32-bit, same clock
    domain).

    Developed on Stratix V (5SGSMD5) with DDR3L-1600 x8 devices (72-bit, ECC) at 800 MHz, quarter rate.
    """
    def __init__(self, platform, pads, rzq_pad, refclk, refclk_freq, mem_clk_freq,
        rate           = "quarter",
        ecc            = False,
        max_burstcount = 4,
        config         = None,
        clock_domain   = "uniphy",
        name           = "uniphy_ddr3",
        with_ctrl      = False,
        with_csr       = True):
        assert rate in ["half", "quarter"]
        assert 1 <= max_burstcount <= 128 and (max_burstcount & (max_burstcount - 1)) == 0
        self.platform     = platform
        self.family       = uniphy_device_family(platform.device)
        self.clock_domain = clock_domain
        self.name         = name

        # Geometry ---------------------------------------------------------------------------------
        config     = {} if config is None else dict(config)
        dq_width   = len(pads.dq)
        dqs_width  = len(pads.dqs_p)
        rate_ratio = {"half": 2, "quarter": 4}[rate]
        col_width  = config.get("MEM_COL_ADDR_WIDTH", 10)
        cs_width   = len(pads.cs_n)
        if ecc:
            if dq_width % 72:
                raise ValueError("Altera UniPHY DDR3 ECC needs a 72-bit (or multiple of 72) interface.")
            dq_width_user = dq_width - dq_width//9
        else:
            dq_width_user = dq_width
        self.data_width = 2*rate_ratio*dq_width_user
        self.size       = 2**(len(pads.a) + col_width + len(pads.ba))*cs_width*dq_width_user//8
        self.adr_width  = int(log2(self.size//(self.data_width//8)))

        # IP Parameters ----------------------------------------------------------------------------
        self.ip_params = {
            # Memory interface.
            "MEM_FORMAT"                      : "DISCRETE",
            "MEM_DQ_WIDTH"                    : dq_width,
            "MEM_DQ_PER_DQS"                  : dq_width//dqs_width,
            "MEM_ROW_ADDR_WIDTH"              : len(pads.a),
            "MEM_COL_ADDR_WIDTH"              : col_width,
            "MEM_BANKADDR_WIDTH"              : len(pads.ba),
            "MEM_CS_WIDTH"                    : cs_width,
            "MEM_CK_WIDTH"                    : len(pads.clk_p),
            "MEM_CLK_EN_WIDTH"                : len(pads.cke),
            "MEM_IF_DM_PINS_EN"               : hasattr(pads, "dm"),
            # Clocking.
            "RATE"                            : rate.capitalize(),
            "MEM_CLK_FREQ"                    : mem_clk_freq/1e6,
            "REF_CLK_FREQ"                    : refclk_freq/1e6,
            # Controller.
            "AVL_MAX_SIZE"                    : max_burstcount,
            "CTL_ECC_ENABLED"                 : ecc,
            "CTL_ECC_AUTO_CORRECTION_ENABLED" : ecc,
            "CTL_CSR_ENABLED"                 : ecc or with_ctrl, # The IP requires it with ECC.
            "CTL_CSR_CONNECTION"              : "EXPORT",
        }
        self.ip_params.update(config)

        # Signals ----------------------------------------------------------------------------------
        self.rst         = Signal() # Global reset (PLL, PHY and controller): recalibrates.
        self.init_done   = Signal() # Controller initialized (clock_domain).
        self.cal_success = Signal() # Calibration succeeded (clock_domain).
        self.cal_fail    = Signal() # Calibration failed (clock_domain).

        self.bus = AvalonMMInterface(data_width=self.data_width, adr_width=self.adr_width)
        if with_ctrl:
            self.ctrl = AvalonMMInterface(data_width=32, adr_width=16)

        # # #

        # Clock Domain (AFI clock) -----------------------------------------------------------------
        afi_clk     = Signal()
        afi_reset_n = Signal()
        setattr(self, f"cd_{clock_domain}", ClockDomain(clock_domain))
        cd = getattr(self, f"cd_{clock_domain}")
        self.comb += [
            cd.clk.eq(afi_clk),
            cd.rst.eq(~afi_reset_n),
        ]

        # Instance Ports ---------------------------------------------------------------------------
        avl_waitrequest_n = Signal()
        burstcount_width  = int(log2(max_burstcount)) + 1
        self.comb += self.bus.waitrequest.eq(~avl_waitrequest_n)
        self.uniphy_params = dict(
            # Clocks / Resets.
            i_pll_ref_clk_clk      = refclk,
            i_global_reset_reset_n = ~self.rst,
            i_soft_reset_reset_n   = ~self.rst,
            o_afi_clk_clk          = afi_clk,
            o_afi_reset_reset_n    = afi_reset_n,

            # Memory.
            o_memory_mem_a       = pads.a,
            o_memory_mem_ba      = pads.ba,
            o_memory_mem_ck      = pads.clk_p,
            o_memory_mem_ck_n    = pads.clk_n,
            o_memory_mem_cke     = pads.cke,
            o_memory_mem_cs_n    = pads.cs_n,
            o_memory_mem_ras_n   = pads.ras_n,
            o_memory_mem_cas_n   = pads.cas_n,
            o_memory_mem_we_n    = pads.we_n,
            o_memory_mem_reset_n = pads.reset_n,
            o_memory_mem_odt     = pads.odt,
            io_memory_mem_dq     = pads.dq,
            io_memory_mem_dqs    = pads.dqs_p,
            io_memory_mem_dqs_n  = pads.dqs_n,
            i_oct_rzqin          = rzq_pad,

            # Status.
            o_status_local_init_done   = self.init_done,
            o_status_local_cal_success = self.cal_success,
            o_status_local_cal_fail    = self.cal_fail,

            # Avalon-MM.
            i_avl_address            = self.bus.address,
            i_avl_writedata          = self.bus.writedata,
            i_avl_byteenable         = self.bus.byteenable,
            i_avl_read               = self.bus.read,
            i_avl_write              = self.bus.write,
            i_avl_burstcount         = self.bus.burstcount[:burstcount_width],
            i_avl_beginbursttransfer = self.bus.burstbegin,
            o_avl_readdata           = self.bus.readdata,
            o_avl_readdatavalid      = self.bus.readdatavalid,
            o_avl_waitrequest_n      = avl_waitrequest_n,
        )
        if hasattr(pads, "dm"):
            self.uniphy_params["o_memory_mem_dm"] = pads.dm
        if ecc:
            self.uniphy_params.update(
                o_avl_rdata_error_local_rdata_error = Open(),
                o_ecc_interrupt_ecc_interrupt       = Open(),
            )
        if self.ip_params["CTL_CSR_ENABLED"]:
            ctrl = self.ctrl if with_ctrl else AvalonMMInterface(data_width=32, adr_width=16)
            self.uniphy_params.update(
                i_csr_address       = ctrl.address,
                i_csr_writedata     = ctrl.writedata,
                i_csr_byteenable    = ctrl.byteenable,
                i_csr_read          = ctrl.read,
                i_csr_write         = ctrl.write,
                o_csr_readdata      = ctrl.readdata,
                o_csr_readdatavalid = ctrl.readdatavalid,
                o_csr_waitrequest   = ctrl.waitrequest,
            )

        # CSRs -------------------------------------------------------------------------------------
        if with_csr:
            self.add_csr()

    def add_csr(self):
        self.control = CSRStorage(fields=[
            CSRField("reset", size=1, offset=0, description="Hold the PLL, PHY and controller in reset (calibration restarts on release)."),
        ])
        self.status = CSRStatus(fields=[
            CSRField("init_done",   size=1, offset=0, description="Controller initialized."),
            CSRField("cal_success", size=1, offset=1, description="Calibration succeeded."),
            CSRField("cal_fail",    size=1, offset=2, description="Calibration failed."),
        ])

        # # #

        self.comb += self.rst.eq(self.control.fields.reset)
        self.specials += [
            MultiReg(self.init_done,   self.status.fields.init_done),
            MultiReg(self.cal_success, self.status.fields.cal_success),
            MultiReg(self.cal_fail,    self.status.fields.cal_fail),
        ]

    # Platform Designer System ---------------------------------------------------------------------

    def get_tcl(self):
        name = self.name
        tcl  = []
        tcl.append("package require qsys")
        tcl.append(f"create_system {name}")
        tcl.append(f"set_project_property DEVICE_FAMILY {{{self.family}}}")
        tcl.append(f"set_project_property DEVICE {{{self.platform.device}}}")

        # Controller Instance.
        tcl.append("add_instance ddr3 altera_mem_if_ddr3_emif")
        for param, value in self.ip_params.items():
            tcl.append(f"set_instance_parameter_value ddr3 {{{param}}} {{{uniphy_tcl_value(value)}}}")

        # Exports (ports are named <interface>_<signal>).
        exports = [
            ("pll_ref_clk",  "clock",   "end"),
            ("global_reset", "reset",   "end"),
            ("soft_reset",   "reset",   "end"),
            ("afi_clk",      "clock",   "start"),
            ("afi_reset",    "reset",   "start"),
            ("memory",       "conduit", "end"),
            ("oct",          "conduit", "end"),
            ("status",       "conduit", "end"),
            ("avl",          "avalon",  "end"),
        ]
        if self.ip_params["CTL_ECC_ENABLED"]:
            exports.append(("avl_rdata_error", "conduit", "end"))
            exports.append(("ecc_interrupt",   "conduit", "end"))
        if self.ip_params["CTL_CSR_ENABLED"]:
            exports.append(("csr", "avalon", "end"))
        for export, kind, direction in exports:
            tcl.append(f"add_interface {export} {kind} {direction}")
            tcl.append(f"set_interface_property {export} EXPORT_OF ddr3.{export}")

        tcl.append(f"save_system {name}.qsys")
        return tcl

    def get_pin_assignments_script(self):
        # Intel's pin assignment script for this instance (IO standards, terminations, global
        # clocks, PLL compensation...), run on the synthesized netlist.
        return f"{self.name}/synthesis/submodules/{self.name}_ddr3_p0_pin_assignments.tcl"

    def do_finalize(self):
        toolchain = self.platform.toolchain
        toolchain.add_qsys_system(self.name, self.get_tcl())
        toolchain.pre_fit_commands.append(f"quartus_sta -t {self.get_pin_assignments_script()} {{build_name}}")
        # The reset input (from sys, resynchronized by the controller) and the crossings to `bus`
        # (LiteX synchronizers) are asynchronous: cut sys from the controller's clocks, which its SDC
        # names after its PLL outputs (<instance>|ddr3|pll0|pll_*).
        toolchain.additional_sdc_commands.append(
            f"set_clock_groups -asynchronous -group [get_clocks {{sys_clk}}] -group [get_clocks {{*{self.name}|ddr3|pll0|*}}]")
        self.specials += Instance(self.name, **self.uniphy_params)

# Altera UniPHY DDR3 SoC Integration ---------------------------------------------------------------

def add_altera_uniphy_ddr3(soc, ddr, size, origin=None, name="main_ram"):
    """Map the UniPHY DDR3 controller on the SoC bus (as main RAM by default).

    The SoC bus reaches `ddr.bus` through a clock domain crossing to the controller's AFI clock,
    a data width conversion to the controller's word and a single-beat Wishbone to Avalon-MM bridge.
    """
    if origin is None:
        origin = soc.mem_map.get(name, None)
    if origin is None:
        raise ValueError("Altera UniPHY DDR3 {} origin is not defined.".format(name))
    if not 0 < size <= ddr.size:
        raise ValueError("Altera UniPHY DDR3 {} size must be in (0, 0x{:x}].".format(name, ddr.size))

    wb2avl = Wishbone2AvalonMM(
        data_width           = ddr.bus.data_width,
        avalon_address_width = ddr.bus.adr_width,
    )
    wb2avl = ClockDomainsRenamer(ddr.clock_domain)(wb2avl)
    soc.add_module(name=f"{name}_wb2avl", module=wb2avl)
    soc.comb += wb2avl.w2a_avl.connect(ddr.bus)
    soc.bus.add_slave(
        name         = name,
        slave        = wb2avl.w2a_wb,
        region       = SoCRegion(origin=origin, size=size, mode="rwx"),
        strip_origin = True,
        clock_domain = ddr.clock_domain,
    )
    return wb2avl.w2a_wb
