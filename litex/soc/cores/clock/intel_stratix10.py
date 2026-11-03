#
# This file is part of LiteX.
#
# Copyright (c) 2026 blurbdust <blurbdust@gmail.com>
# SPDX-License-Identifier: BSD-2-Clause

# Altera Stratix 10 I/O PLL (fourteennm_iopll).
#
# fourteennm_iopll is not the same kind of primitive as the Agilex tennm_ph2_iopll that AgilexPLL
# drives. tennm_ph2_iopll takes logical dividers and lets Quartus legalize them; fourteennm_iopll
# takes the physical counter settings (high/low split, bypass, duty tweak, phase preset) plus the
# analog loop-filter settings, and Quartus rejects the instance if they disagree with the frequency
# strings. Everything below is therefore read out of the tools, not from a datasheet:
#
#   Limits         : ::quartus::pll::legality::get_legal_{refclk,vco,m_cnt,n_cnt}_range,
#                    device family "Stratix 10", device type IOPLL (Quartus Prime Pro 26.1.1).
#   Counter split  : ::quartus::pll::legality::get_physical_parameters_for_generation.
#   cp/bw/ripplecap: ::quartus::pll::legality::get_physical_cp_bw_values, "Low" bandwidth preset,
#                    which is what the IOPLL IP itself emits.
#   Fixed params   : $QUARTUS_ROOTDIR/../ip/altera/altera_iopll/wrappers/stratix10_altera_iopll.v,
#                    cross-checked against a generated altera_iopll instance for this device.
#   SDC recipe     : $QUARTUS_ROOTDIR/../ip/altera/altera_iopll/simple_iopll.sdc.

from migen import *

from litex.gen import *

from litex.soc.cores.clock.common import *
from litex.soc.cores.clock.intel_common import *

# Helpers ------------------------------------------------------------------------------------------

def _counter_config(divide):
    # Physical split of a logical divider, as returned by get_physical_parameters_for_generation:
    # a divide of 1 bypasses the counter (and parks high/low at 256), an even divide splits evenly,
    # an odd divide puts the extra cycle in "high" and asks the counter for the 50% duty tweak.
    if divide == 1:
        return dict(high=256, low=256, bypass_en="true", duty_tweak_en="false")
    return dict(
        high          = (divide + 1)//2,
        low           = divide//2,
        bypass_en     = "false",
        duty_tweak_en = {True: "false", False: "true"}[divide % 2 == 0],
    )

def _cp_bw_config(m):
    # get_physical_cp_bw_values("Stratix 10", IOPLL, bw_setting=Low) is a step function of M only.
    # Swept M over its full 4..160 range; these are the seven distinct results.
    for m_max, cp, bw, ripplecap in [
        (  5,  3, 3, 0),
        ( 15,  4, 3, 0),
        ( 23,  4, 3, 2),
        ( 43,  4, 4, 0),
        ( 64,  4, 5, 2),
        (124,  4, 6, 2),
        (160,  6, 6, 2),
    ]:
        if m <= m_max:
            return dict(
                cp        = f"pll_cp_setting{cp}",
                bw        = f"pll_bw_res_setting{bw}",
                ripplecap = f"pll_ripplecap_setting{ripplecap}",
            )
    raise ValueError(f"M divider {m} outside the 4-160 range Quartus reports for Stratix 10.")

def _freq_mhz(freq):
    # The IOPLL IP rounds frequency strings to 6 decimals in MHz (round_freq in iopll.tcl). Quartus
    # re-derives the output frequency from vco/counters and errors out if the string disagrees.
    return "{:.6f} MHz".format(freq/1e6)

# Altera Stratix 10 --------------------------------------------------------------------------------

class Stratix10PLL(IntelClocking):
    # outclk is [8:0] and the atom has c counters 0 to 8 (fourteennm_atoms.sv), so 9 outputs. This
    # is the count StratixVPLL got wrong (it claimed 18 against an ALTPLL that has 6).
    nclkouts_max         = 9
    n_div_range          = (1, 110+1)
    m_div_range          = (4, 160+1)
    # Swept: 510 splits into high=low=255, 511 and above fall back to a bypassed counter, so 510.
    c_div_range          = (1, 510+1)
    # Swept: validate_pre_c_counters accepts a PFD of 325 MHz and rejects 330, accepts 10 and
    # rejects 9. Same window Agilex uses.
    clkin_pfd_freq_range = (10e6, 325e6)

    def __init__(self, platform, speedgrade="-2"):
        self.logger = logging.getLogger("Stratix10PLL")
        self.platform   = platform
        self.clkin_name = None
        self.logger.info("Creating Stratix10PLL, {}.".format(colorer("speedgrade {}".format(speedgrade))))

        self.clkin_freq_range = {
            "-1" : (10e6, 1100e6),
            "-2" : (10e6,  900e6),
            "-3" : (10e6,  750e6),
        }[speedgrade]

        self.vco_freq_range = {
            "-1" : (600e6, 1600e6),
            "-2" : (600e6, 1434e6),
            "-3" : (600e6, 1280e6),
        }[speedgrade]

        # The PLL itself can bypass the C counter and hand the raw VCO to the fabric, so this is the
        # VCO ceiling. It is not a fabric routing limit: no public number for that was established,
        # and STA is what has to reject an over-fast domain.
        self.clko_freq_range = (0e6, self.vco_freq_range[1])

        IntelClocking.__init__(self)

        self.clko = Signal(self.nclkouts_max)

    def register_clkin(self, clkin, freq):
        if isinstance(clkin, Signal):
            self.clkin_name = clkin.name_override
        elif isinstance(clkin, ClockSignal):
            self.clkin_name = f"{clkin.cd}_clk"
        else:
            raise ValueError
        super().register_clkin(clkin, freq)

    def create_clkout(self, cd, freq, phase=0, margin=1e-2, with_reset=True):
        check_freq_range(freq, self.clko_freq_range, "Output clock frequency")
        check_margin(margin)
        check_clkout_cd_unused(self, cd)
        check_clkout_count(self.nclkouts, self.nclkouts_max)
        clkout = Signal()
        self.clkouts[self.nclkouts] = ClkOutNamed(clkout, freq, phase, margin, cd.clk.name_override)
        if not hasattr(cd.clk, "keep"):
            cd.clk.attr.add("keep")
        connect_clkout(self, cd, clkout, reset=~self.locked, with_reset=with_reset)
        create_clkout_log(self.logger, cd.name, freq, margin, self.nclkouts)
        self.nclkouts += 1

    def compute_config(self):
        check_clkin_registered(hasattr(self, "clkin"))
        check_clkouts(self.nclkouts)
        valid_configs = []

        # Keep N to the values that put the PFD in range.
        min_n = math.ceil(self.clkin_freq/self.clkin_pfd_freq_range[1])
        max_n = math.floor(self.clkin_freq/self.clkin_pfd_freq_range[0])
        min_n = max(min_n, self.n_div_range[0])
        max_n = min(max_n + 1, self.n_div_range[1])

        if min_n > max_n:
            raise ValueError("No valid N divider found for PFD frequency constraints")

        for n in range(min_n, max_n):
            pfd_freq = self.clkin_freq/n

            min_m = math.ceil(self.vco_freq_range[0]/pfd_freq)
            max_m = math.floor(self.vco_freq_range[1]/pfd_freq)
            min_m = max(min_m, self.m_div_range[0])
            max_m = min(max_m + 1, self.m_div_range[1])

            for m in range(min_m, max_m):
                vco_freq = pfd_freq*m
                if not (self.vco_freq_range[0] <= vco_freq <= self.vco_freq_range[1]):
                    continue

                config = {
                    "n"        : n,
                    "m"        : m,
                    "pfd_freq" : pfd_freq,
                    "vco_freq" : vco_freq,
                }

                config_valid = True
                total_error  = 0.0
                max_error    = 0.0

                for i in range(len(self.clkouts)):
                    clkout      = self.clkouts[i]
                    target_freq = clkout.freq
                    ideal_c     = vco_freq/target_freq

                    best_c     = None
                    best_error = float("inf")

                    ideal_c_i = int(ideal_c)
                    loop_c    = {
                        True:  [ideal_c_i],                              # exact frequency
                        False: [math.floor(ideal_c), math.ceil(ideal_c)] # approx frequency
                    }[ideal_c_i == ideal_c]

                    for test_c in loop_c:
                        if test_c < self.c_div_range[0] or test_c >= self.c_div_range[1]:
                            continue
                        actual_freq = vco_freq/test_c
                        if not (self.clko_freq_range[0] <= actual_freq <= self.clko_freq_range[1]):
                            continue
                        error = abs(actual_freq - target_freq)
                        if error < best_error:
                            best_error = error
                            best_c     = test_c

                    if best_c is None or best_error > target_freq*clkout.margin:
                        config_valid = False
                        break

                    error_pct    = best_error/target_freq
                    total_error += error_pct
                    max_error    = max(max_error, error_pct)

                    config[f"clk{i}_freq"]   = vco_freq/best_c
                    config[f"clk{i}_divide"] = best_c
                    config[f"clk{i}_phase"]  = clkout.phase

                if config_valid:
                    config["total_error"] = total_error
                    config["max_error"]   = max_error
                    valid_configs.append(config)

        if not valid_configs:
            raise pll_config_error(self.clkin_freq, self.clkouts, msg="No valid PLL configuration found")

        # Sort by output error, then by VCO frequency (highest first).
        valid_configs.sort(key=lambda x: (x["max_error"], x["total_error"], -x["vco_freq"]))
        best_config = valid_configs[0]

        compute_config_log(self.logger, best_config)

        return best_config

    def do_finalize(self):
        config = self.compute_config()

        vco_freq      = config["vco_freq"]
        vco_period_ps = 1e12/vco_freq
        vco_tap_ps    = vco_period_ps/8 # 8 VCO phase taps feed the C counter phase mux.

        cp_bw = _cp_bw_config(config["m"])
        m_cnt = _counter_config(config["m"])
        n_cnt = _counter_config(config["n"])

        # Parameters that do not depend on the configuration, taken from stratix10_altera_iopll.v.
        self.params.update(
            p_prot_mode                       = "BASIC",
            p_feedback                        = "direct",
            p_pll_enable                      = "true",
            p_pll_ctrl_override_setting       = "true",
            p_pll_self_reset                  = "false",
            p_pll_powerdown_mode              = "false",
            p_pll_vccr_pd_en                  = "true",
            p_pll_reset_override_mode         = "false",
            p_simple_pll                      = "false",
            p_merging_permitted               = "false",
            p_clock_to_compensate             = 0,

            # Reference clock selection and loss detection.
            p_pll_clkin_0_src                 = "pll_clkin_src_ioclkin_0",
            p_pll_clkin_1_src                 = "pll_clkin_src_ioclkin_0",
            p_pll_sw_refclk_src               = "pll_sw_refclk_src_clk_0",
            p_pll_auto_clk_sw_en              = "false",
            p_pll_manu_clk_sw_en              = "false",
            p_pll_clk_loss_sw_en              = "false",
            p_pll_clk_sw_dly                  = 0,
            p_pll_clk_loss_edge               = "pll_clk_loss_rising_edge",
            p_pll_clkloss_det_en              = "true",
            p_pll_ref_clkloss_fltr_sel        = "pll_ref_clkloss_fltr_setting1",

            # Feedback path. "direct" compensation takes the M counter output.
            p_pll_fbclk_mux_1                 = "pll_fbclk_mux_1_glb",
            p_pll_fbclk_mux_2                 = "pll_fbclk_mux_2_m_cnt",
            p_pll_m_counter_in_src            = "c_m_cnt_in_src_ph_mux_clk",
            p_m_counter_scratch               = 1,

            # Lock detect.
            p_pll_lock_fltr_cfg               = 100,
            p_pll_unlock_fltr_cfg             = 2,
            p_pll_lockdet_sel                 = "lckdet_setting4",
            p_pll_lockdet_hys_sel             = "lckdet_hys_setting4",

            # External clock outputs are unused but the wrapper still enables the buffers.
            p_pll_extclk_0_cnt_src            = "pll_extclk_cnt_src_vss",
            p_pll_extclk_0_enable             = "true",
            p_pll_extclk_1_cnt_src            = "pll_extclk_cnt_src_vss",
            p_pll_extclk_1_enable             = "true",
            p_pll_c0_extclk_dllout_en         = "false",
            p_pll_c1_extclk_dllout_en         = "false",
            p_pll_c2_extclk_dllout_en         = "false",
            p_pll_c3_extclk_dllout_en         = "false",

            # Calibration. The SDM calibrates the PLL at configuration time.
            p_cal_converge                    = "false",
            p_cal_error                       = "cal_clean",
            p_pll_cal_done                    = "false",
            p_pll_defer_cal_user_mode         = "false",
            p_pll_cal_freqcal_en              = "true",
            p_pll_cal_freqcal_rstb            = "freqcal_reset",
            p_pll_cal_offset_vreg0            = 0,
            p_pll_cal_offset_vreg1            = 0,
            p_pll_freqcal_biasctl             = "freqcal_bias_setting1",
            p_pll_freqcal_en                  = "true",
            p_pll_freqcal_req_flag            = "true",
            p_pll_user_handle_cal_fail        = "nios_control",

            # Dynamic reconfiguration is not exposed.
            p_pll_dprio_base_addr             = 0,
            p_pll_uc_channel_base_addr        = 0,
            p_pll_dprio_broadcast_en          = "false",
            p_pll_dprio_cvp_inter_sel         = "false",
            p_pll_dprio_extra_csr             = 0,
            p_pll_dprio_power_iso_en          = "false",
            p_pll_dprio_force_inter_sel       = "false",
            p_pll_dprio_cr_dprio_interface_sel= 3,
            p_pll_dprio_r_calibration_en_ctrl = "r_calibration_en",
        )

        # Delay chains and VCO phase taps: all enabled, as the wrapper does.
        for i in range(4):
            self.params[f"p_pll_dly_{i}_enable"] = "true"
        for i in range(8):
            self.params[f"p_pll_vco_ph{i}_en"]   = "true"

        # Loop filter.
        self.params.update(
            p_bw_mode                = "low_bw",
            p_pll_bwctrl             = cp_bw["bw"],
            p_pll_cp_current_setting = cp_bw["cp"],
            p_pll_cp_compensation    = "false",
            p_pll_ripplecap_ctrl     = cp_bw["ripplecap"],
        )

        # Frequencies. Quartus re-derives each output from vco/counters and errors out on mismatch.
        self.params.update(
            p_reference_clock_frequency = _freq_mhz(self.clkin_freq),
            p_vco_frequency             = _freq_mhz(vco_freq),
        )

        # M/N counters.
        self.params.update(
            p_pll_m_counter_high            = m_cnt["high"],
            p_pll_m_counter_low             = m_cnt["low"],
            p_pll_m_counter_bypass_en       = m_cnt["bypass_en"],
            p_pll_m_counter_even_duty_en    = m_cnt["duty_tweak_en"],
            p_pll_n_counter_high            = n_cnt["high"],
            p_pll_n_counter_low             = n_cnt["low"],
            p_pll_n_counter_bypass_en       = n_cnt["bypass_en"],
            p_pll_n_counter_odd_div_duty_en = n_cnt["duty_tweak_en"],
        )

        # C counters. Every one of the 9 has to be given a setting: an unused counter is parked
        # bypassed with out_en false and a "0 ps" frequency, which is what the IP emits and what
        # keeps a counter nobody asked for from driving a clock network.
        for i in range(self.nclkouts_max):
            used = i < len(self.clkouts)
            if used:
                c_cnt      = _counter_config(config[f"clk{i}_divide"])
                clk_freq   = config[f"clk{i}_freq"]
                phase_ps   = (1e12/clk_freq)*config[f"clk{i}_phase"]/360
                phase_taps = round(phase_ps/vco_tap_ps)
                # c_prst counts whole VCO cycles of preset (1 means none), the phase mux picks the
                # remaining eighth. Quartus caps c_prst at 256.
                prst    = 1 + phase_taps//8
                ph_mux  = phase_taps % 8
                if not (1 <= prst <= 256):
                    raise ValueError(f"ClkOut{i} phase of {config[f'clk{i}_phase']} degrees needs a "
                                     f"C counter preset of {prst}, outside the 1-256 Quartus allows.")
                freq_str = _freq_mhz(clk_freq)
            else:
                c_cnt    = _counter_config(1)
                prst     = 1
                ph_mux   = 0
                phase_ps = 0
                freq_str = "0 ps"

            self.params[f"p_output_clock_frequency_{i}"]     = freq_str
            self.params[f"p_phase_shift_{i}"]                = "{} ps".format(round(phase_ps))
            self.params[f"p_duty_cycle_{i}"]                 = 50
            self.params[f"p_pll_c{i}_out_en"]                = {True: "true", False: "false"}[used]
            self.params[f"p_pll_c{i}_out_global_en"]         = "true"
            self.params[f"p_pll_c_counter_{i}_high"]         = c_cnt["high"]
            self.params[f"p_pll_c_counter_{i}_low"]          = c_cnt["low"]
            self.params[f"p_pll_c_counter_{i}_bypass_en"]    = c_cnt["bypass_en"]
            self.params[f"p_pll_c_counter_{i}_even_duty_en"] = c_cnt["duty_tweak_en"]
            self.params[f"p_pll_c_counter_{i}_prst"]         = prst
            self.params[f"p_pll_c_counter_{i}_ph_mux_prst"]  = ph_mux
            self.params[f"p_pll_c_counter_{i}_in_src"]       = "c_m_cnt_in_src_ph_mux_clk"
            self.params[f"p_clock_name_{i}"]                 = ""
            self.params[f"p_clock_name_global_{i}"]          = "false"

        # Reset. cal_ok gates the user reset so it cannot interrupt calibration, and permit_cal is
        # tied high because there is no upstream PLL to wait for. Both come from the wrapper.
        cal_ok = Signal()
        rst_n  = Signal()
        self.comb += rst_n.eq(~(self.reset & cal_ok))

        self.params.update(
            # Clk/Reset.
            i_refclk           = Cat(self.clkin, Constant(0, 3)),
            i_rst_n            = rst_n,
            i_dps_rst_n        = rst_n,
            i_dprio_rst_n      = rst_n,
            o_lock             = self.locked,
            o_cal_ok           = cal_ok,

            # Output Clocks.
            o_outclk           = self.clko,

            # Dynamic reconfiguration / phase shift, unused.
            i_clken            = Constant(0, 2),
            i_cnt_sel          = Constant(0, 4),
            i_dprio_clk        = Constant(0, 1),
            i_dprio_address    = Constant(0, 9),
            i_read             = Constant(0, 1),
            i_write            = Constant(0, 1),
            i_writedata        = Constant(0, 8),
            i_num_phase_shifts = Constant(0, 3),
            i_phase_en         = Constant(0, 1),
            i_up_dn            = Constant(0, 1),

            # Calibration bus, driven by the SDM.
            i_uc_cal_addr      = Constant(0, 20),
            i_uc_cal_clk       = Constant(0, 1),
            i_uc_cal_read      = Constant(0, 1),
            i_uc_cal_write     = Constant(0, 1),
            i_uc_cal_writedata = Constant(0, 8),

            # Static tie-offs.
            i_core_refclk         = Constant(0, 1),
            i_csr_clk             = Constant(1, 1),
            i_csr_en              = Constant(1, 1),
            i_csr_in              = Constant(1, 1),
            i_extswitch           = Constant(0, 1),
            i_fbclk_in            = Constant(0, 1),
            i_fblvds_in           = Constant(0, 1),
            i_mdio_dis            = Constant(0, 1),
            i_pfden               = Constant(1, 1),
            i_pipeline_global_en_n= Constant(0, 1),
            i_pll_cascade_in      = Constant(0, 1),
            i_pma_csr_test_dis    = Constant(1, 1),
            i_scan_mode_n         = Constant(1, 1),
            i_scan_shift_n        = Constant(1, 1),
            i_user_mode           = Constant(1, 1),
            i_zdb_in              = Constant(0, 1),
        )

        for c in range(self.nclkouts):
            self.comb += self.clkouts[c].clk.eq(self.clko[c])

        inst = self.clkin_name + "_pll"
        self.specials += Instance("fourteennm_iopll", name=inst, **self.params)

        # Timing constraints, following simple_iopll.sdc: the outclk pins are generated clocks off
        # the refclk pin, through the N counter register when N is not bypassed.
        sdc     = self.platform.toolchain.clock_constraints
        refclk  = f"{inst}|refclk[0]"
        ndiv    = config["n"]
        sdc.append("# ------------------------- #")
        sdc.append("# -                       - #")
        sdc.append("# --- OUTPUT PLL CLOCKS --- #")
        sdc.append("# -                       - #")
        sdc.append("# ------------------------- #")

        if ndiv > 1:
            nname   = f"{inst}_n_cnt_clk"
            ntarget = f"{inst}~ncntr_reg"
            sdc.append(f"create_generated_clock -add -name {nname} -multiply_by 1 -divide_by {ndiv} \\")
            sdc.append(f"    -source [get_pins {{{refclk}}}] [get_registers {{{ntarget}}}]")
            source = f"[get_registers {{{ntarget}}}]"
        else:
            source = f"[get_pins {{{refclk}}}]"

        for i in range(len(self.clkouts)):
            clkout = self.clkouts[i]
            name   = clkout.name if clkout.name else f"{inst}_outclk{i}"
            target = f"{inst}|outclk[{i}]"
            div    = config[f"clk{i}_divide"]*{True: 1, False: ndiv}[ndiv > 1]
            sdc.append(f"create_generated_clock -add -name {name} \\")
            sdc.append(f"    -duty_cycle 50 -multiply_by {config['m']} -divide_by {div} -phase {clkout.phase} \\")
            sdc.append(f"    -source {source} [get_pins {{{target}}}]")
