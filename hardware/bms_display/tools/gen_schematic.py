#!/usr/bin/env python3
"""Generate the schematic (KiCad 10) of the battery + e-paper top board for the GLONASS carrier.

    python gen_schematic.py          (any Python 3; reads the KiCad 10 symbol libraries)

Writes ../kicad/glonass_bms.kicad_sch: one A3 sheet in seven titled blocks. Project symbols (TPS61023,
MAX17048, TLV6700, FS8205A) live in ../kicad/glonass_bms.kicad_sym and are
copied into the sheet's symbol cache unchanged. PARTS is the bill of materials; EXPECTED is the intended
netlist, written independently of the drawing and compared with KiCad's own netlist by check_schematic.py.
gen_pcb.py takes the nets from KiCad's netlist export.
"""
import os, sys, uuid, copy
sys.path.insert(0, os.path.dirname(__file__))
from sexpr import parse, dump, find, find1, Q

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "kicad")
SYSLIB = os.environ.get("KICAD10_SYMBOL_DIR", r"C:\Program Files\KiCad\10.0\share\kicad\symbols")
PROJLIB = os.path.join(OUT, "glonass_bms.kicad_sym")
PROJ = "glonass_bms"
ROOT = "3f6c1d2e-8a41-4b7e-9c55-6d0b2a7e1b01"      # fixed root uuid: stable instance paths across runs

R04 = "Resistor_SMD:R_0402_1005Metric"
R06 = "Resistor_SMD:R_0603_1608Metric"
C04 = "Capacitor_SMD:C_0402_1005Metric"
C06 = "Capacitor_SMD:C_0603_1608Metric"
C08 = "Capacitor_SMD:C_0805_2012Metric"
UR = "UNI-ROYAL"


def RES(v, mpn, lcsc, fp=R04):
    return (v, fp, UR, mpn, lcsc)


C100N = ("100nF", C04, "Samsung", "CL05B104KO5NNNC", "C1525")
C10N = ("10nF", C04, "Samsung", "CL05B103KB5NNNC", "C15195")
C1U = ("1uF 50V", C06, "Samsung", "CL10A105KB8NNNC", "C15849")   # JLCPCB Basic part; 50 V for the panel's VGH / VGL
C4U7 = ("4.7uF 25V", C08, "Samsung", "CL21A475KAQNNNE", "C1779")
C10U = ("10uF 25V", C08, "Samsung", "CL21A106KAYNNNE", "C15850")
C22U = ("22uF 25V", C08, "Samsung", "CL21A226MAQNNNE", "C45783")
# 0603 (0.8 mm, may sit over the RF module), about 8 uF left at 4.4 V: the BQ24074 asks for 4.7-47 uF on OUT and BAT
C22U06 = ("22uF 6.3V", C06, "Samsung", "CL10A226MQ8NRNC", "C59461")
MBR = ("MBR0530", "Diode_SMD:D_SOD-123", "onsemi", "MBR0530T1G", "C82046")
FP_SOT236 = "Package_TO_SOT_SMD:SOT-23-6"

# ref: (lib_id, (value, footprint, MFR, MPN, LCSC), description). Positions are set in build().
PARTS = {
    # USB-C input and current advertisement
    "J1": ("Connector:USB_C_Receptacle_USB2.0_16P", ("USB-C", "glonass_bms:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
           "HRO", "TYPE-C-31-M-12", "C165948"), "USB-C charging input (power only)"),
    "R1": ("Device:R", RES("5.1k", "0402WGF5101TCE", "C25905"), "CC1 sink pull-down (Rd)"),
    "R2": ("Device:R", RES("5.1k", "0402WGF5101TCE", "C25905"), "CC2 sink pull-down (Rd)"),
    "R3": ("Device:R", RES("100k", "0402WGF1003TCE", "C25741"), "CC averaging"),
    "R4": ("Device:R", RES("100k", "0402WGF1003TCE", "C25741"), "CC averaging"),
    "R27": ("Device:R", RES("3.3M", "0402WGF3304TCE", "C270613"),
            "CC_SUM offset from VSYS: U3B trips at about 0.68 V on the active CC line (Type-C 1.5 A band starts at 0.70 V)"),
    "C2": ("Device:C", C10N, "CC_SUM filter, at U3 pin 4"),
    "U7": ("glonass_bms:TPD2E2U06DRL", ("TPD2E2U06", "Package_TO_SOT_SMD:SOT-553", "Texas Instruments",
           "TPD2E2U06DRLR", "C1972959"), "ESD protection of CC1 / CC2 at the USB-C receptacle (5.5 V, 1.5 pF)"),
    "D5": ("Diode:SMF15A", ("SMF15A", "Diode_SMD:D_SOD-123F", "Littelfuse", "SMF15A", "C151294"),
           "VBUS TVS at the receptacle: 15 V standoff, 24.4 V clamp, below U1's 28 V input rating"),
    # charger
    "U1": ("Battery_Management:BQ24074RGT", ("BQ24074RGT", "glonass_bms:VQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm_AxisVias",
           "Texas Instruments", "BQ24074RGTR", "C54313"), "1-cell Li-ion charger with power path, OUT held at 4.4 V max"),
    "C1": ("Device:C", C1U, "Charger input"),
    "C3": ("Device:C", C22U06, "Charger OUT (system)"),
    "C4": ("Device:C", C22U06, "Charger BAT"),
    "R7": ("Device:R", RES("1.2k", "0402WGF1201TCE", "C25862"),
           "Input current limit 1610 / 1.2k = 1.34 A, 1.43 A max (EN2 = 1, EN1 = 0); 1.1k is the data sheet's minimum"),
    "R8": ("Device:R", RES("887", "0402WGF8870TCE", "C474137"), "Fast-charge current 890 / 887 = 1.0 A"),
    "R9": ("Device:Thermistor_NTC", ("10k NTC", R04, "Murata", "NCP15XH103F03RC", "C77131"),
           "TS: 10k NTC B3380 on the board, charging only between about 0 and 50 C"),
    "R26": ("Device:R", RES("71.5k", "0402WGF7152TCE", "C43534"),
            "Safety timers: fast charge 10 x 48 s/k x 71.5k = 9.5 h, precharge 57 min"),
    "R10": ("Device:R", RES("10k", "0402WGF1002TCE", "C25744"), "PGOOD pull-up"),
    "R11": ("Device:R", RES("1.5k", "0402WGF1501TCE", "C25867"), "Charge LED, about 1.5 mA from VSYS"),
    "D1": ("Device:LED", ("CHG red", "glonass_bms:LED_LiteOn_LTST-S270KRKT", "Lite-On", "LTST-S270KRKT", "C125114"),
           "Charging indicator, side-looking"),
    "Q1": ("Transistor_FET:2N7002", ("2N7002KW", "Package_TO_SOT_SMD:SOT-323_SC-70", "CJ", "2N7002KW", "C504047"),
           "EN2 = not EN1 (SC-70: low enough for the area over the RF module; pins 1 G, 2 S, 3 D)"),
    "R5": ("Device:R", RES("100k", "0402WGF1003TCE", "C25741"), "EN1 pull-up"),
    "R6": ("Device:R", RES("100k", "0402WGF1003TCE", "C25741"), "EN2 pull-up"),
    # battery, protection, fuel gauge
    "J3": ("Connector_Generic:Conn_01x02", ("BATTERY", "glonass_bms:JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal_Drill0.85mm",
           "JST", "S2B-PH-K-S(LF)(SN)", "C173752"), "1-cell LiPo, JST PH, pin 1 = +; Q4-Q6 cut a reversed cell off"),
    # reverse-polarity protection in the cell's + lead. Q4 is held on by R29 and conducts both
    # ways (charge and discharge, so the charger can still wake a pack whose own protection has tripped). Q6 compares
    # the connector's two pins only: with J3 pin 2 above pin 1 it pulls Q5's gate down, and Q5 ties Q4's gate to its
    # source. The charger holding VBAT up cannot turn Q4 back on (a P-FET with its gate tied to GND would be)
    "Q4": ("Transistor_FET:AO3401A", ("AO3401A", "Package_TO_SOT_SMD:SOT-23", "Alpha & Omega Semiconductor", "AO3401A",
           "C15127"), "Reverse-polarity switch in the cell's + lead: on and conducting both ways unless the cell is reversed"),
    "Q5": ("Transistor_FET:AO3401A", ("AO3401A", "Package_TO_SOT_SMD:SOT-23", "Alpha & Omega Semiconductor", "AO3401A",
           "C15127"), "Turns Q4 off (gate to source) when Q6 sees a reversed cell"),
    "Q6": ("Transistor_FET:Si1308EDL", ("Si1308EDL", "Package_TO_SOT_SMD:SOT-323_SC-70", "Vishay",
           "SI1308EDL-T1-GE3", "C469327"), "Reversed-cell detector: on when J3 pin 2 is above pin 1"),
    # R29 1k, not 1M: with 1M, Q4's gate follows its source when a reversed pack is
    # plugged into a live J3 and Q4 stays on (simulated: VBAT to -1.3 V, or Q4 avalanching); R32 keeps the spike on
    # J3 pin 1 off Q5's gate. R29 draws about 4 mA only while a reversed pack sits on J3 with USB in
    "R29": ("Device:R", RES("1k", "0402WGF1001TCE", "C11702"),
            "Holds Q4 on: its gate to the cell's minus, firmly enough to turn Q4 off when a reversed pack is hot-plugged"),
    "R30": ("Device:R", RES("1M", "0402WGF1004TCE", "C26083"), "Holds Q5 off: its gate to VBAT"),
    "R31": ("Device:R", RES("1k", "0402WGF1001TCE", "C11702"),
            "Q6 gate: limits the current if the gate fails, yet fast enough for a reversed cell plugged in hot"),
    "R32": ("Device:R", RES("10k", "0402WGF1002TCE", "C25744"),
            "Q6 drain to Q5's gate: keeps a spike on J3 pin 1 (hot-plug, ESD) off Q5's gate"),
    "U2": ("Battery_Management:DW01A", ("DW01A", FP_SOT236, "PUOLOP", "DW01A", "C351410"),
           "Cell protection: 4.30 V over-charge, 2.50 V over-discharge, 150 mV over-current"),
    "Q2": ("glonass_bms:FS8205A", ("FS8205A", FP_SOT236, "FUXINSEMI", "FS8205A", "C908265"),
           "Protection switches: dual N-MOSFET, common drain"),
    "R12": ("Device:R", RES("100", "0402WGF1000TCE", "C25076"), "DW01A supply filter"),
    "C5": ("Device:C", C100N, "DW01A supply filter"),
    "R13": ("Device:R", RES("1k", "0402WGF1001TCE", "C11702"), "DW01A current sense"),
    "U4": ("glonass_bms:MAX17048", ("MAX17048", "Package_DFN_QFN:DFN-8-1EP_2x2mm_P0.5mm_EP0.6x1.2mm",
           "Analog Devices", "MAX17048G+T10", "C2682616"), "Fuel gauge (ModelGauge), I2C 0x36"),
    "C6": ("Device:C", C100N, "MAX17048 VDD"),
    "R28": ("Device:R", RES("1k", "0402WGF1001TCE", "C11702"), "ALRT series: limits the current if PA3 is driven against ALRT"),
    # switch and low-battery cut-off
    "SW1": ("Switch:SW_SPDT", ("POWER", "glonass_bms:SW_SPDT_SHOUHAN_MSK12C02", "SHOU HAN", "MSK12C02", "C431540"),
            "Power switch: EN_RAIL to VSYS (on) or GND (off)"),
    "U3": ("glonass_bms:TLV6700", ("TLV6700", "Package_TO_SOT_SMD:TSOT-23-6", "Texas Instruments", "TLV6700DDCR", "C2868382"),
           "A: low-battery cut-off with hysteresis; B: USB-C current advertisement"),
    "C7": ("Device:C", C100N, "TLV6700 VDD"),
    "R17": ("Device:R", RES("392k", "0402WGF3923TCE", "C27007"), "Cut-off divider (top)"),
    "R18": ("Device:R", RES("49.9k", "0402WGF4992TCE", "C25897"), "Cut-off divider (bottom)"),
    "R19": ("Device:R", RES("3.3M", "0402WGF3304TCE", "C270613"), "Cut-off hysteresis"),
    "R20": ("Device:R", RES("100k", "0402WGF1003TCE", "C25741"), "BOOST_EN pull-up"),
    "C8": ("Device:C", C100N, "Cut-off filter"),
    # 5 V boost
    "U5": ("glonass_bms:TPS61023", ("TPS61023", "Package_TO_SOT_SMD:SOT-563", "Texas Instruments", "TPS61023DRLR", "C919459"),
           "5 V boost, 1 MHz, true input/output disconnect when disabled; passes VOUT through above 101 % of the setpoint"),
    "L1": ("Device:L", ("1uH", "Inductor_SMD:L_Changjiang_FNR4020S", "cjiang", "FNR4020S1R0MT", "C167822"), "Boost inductor"),
    "C9": ("Device:C", C10U, "Boost input"),
    "C10": ("Device:C", C22U, "Boost output"),
    "C11": ("Device:C", C22U, "Boost output"),
    "R21": ("Device:R", RES("715k", "0402WGF7153TCE", "C270585"), "Feedback: 0.595 V x (1 + 715k / 100k) = 4.85 V"),
    "R22": ("Device:R", RES("100k", "0402WGF1003TCE", "C25741"), "Feedback (bottom)"),
    "C25": ("Device:C", C10U, "Boost input at L1 (the inductor's ripple current)"),
    "C24": ("Device:C", ("220pF", C04, "Samsung", "CL05C221JB5NNNC", "C307445"),
            "Feed-forward across R21: zero at 1 / (2 pi x 715k x 220p) = 1 kHz (TPS61023 8.2.2.4)"),
    # ideal diode between the boost and the carrier
    "U6": ("Power_Management:LM66100DCK", ("LM66100", "Package_TO_SOT_SMD:SOT-363_SC-70-6", "Texas Instruments",
           "LM66100DCKR", "C2869734"), "Ideal diode, CE = VOUT: blocks current from the carrier back into the boost"),
    "C23": ("Device:C", C10U, "+5V_OUT at the ideal diode"),
    "FB1": ("Device:FerriteBead", ("220R", "Inductor_SMD:L_0603_1608Metric", "Murata", "BLM18KG221SN1D", "C88980"),
            "5 V output filter to the carrier: 220 ohm at 100 MHz, 2.2 A, 50 mOhm"),
    "C26": ("Device:C", C10U, "+5V_SW at J2 pin 2"),
    # e-paper driver
    "J4": ("Connector_Generic:Conn_01x24", ("EPD 24-pin", "glonass_bms:BXCONN_FC-05B24P21H20", "BXCONN",
           "FC-05B24P21H20", "C23398820"), "E-paper FPC, Good Display 24-pin SPI interface (GDEY027T91)"),
    "Q3": ("Transistor_FET:Si1308EDL", ("Si1308EDL", "Package_TO_SOT_SMD:SOT-323_SC-70", "Vishay",
           "SI1308EDL-T1-GE3", "C469327"), "Gate-voltage booster switch"),
    "L2": ("Device:L", ("47uH", "Inductor_SMD:L_Changjiang_FNR4030S", "cjiang", "FNR4030S470MT", "C167888"), "Booster inductor"),
    "D2": ("Diode:MBR0530", MBR, "PREVGH rectifier"),
    "D3": ("Diode:MBR0530", MBR, "Charge-pump clamp"),
    "D4": ("Diode:MBR0530", MBR, "PREVGL rectifier"),
    "R23": ("Device:R", RES("1M", "0402WGF1004TCE", "C26083"), "GDR pull-down"),
    "R24": ("Device:R", ("2.2", R06, UR, "0603WAF220KT5E", "C22939"), "Booster current sense"),
    "R25": ("Device:R", RES("100k", "0402WGF1003TCE", "C25741"), "CS# idles high"),
    "C12": ("Device:C", C4U7, "Booster input"),
    "C13": ("Device:C", C1U, "PREVGH"),
    "C14": ("Device:C", C4U7, "Charge pump"),
    "C15": ("Device:C", C1U, "VSH2"),
    "C16": ("Device:C", C1U, "VCI"),
    "C17": ("Device:C", C1U, "VDD (panel core)"),
    "C18": ("Device:C", C1U, "VSH1"),
    "C19": ("Device:C", C1U, "VSL"),
    "C20": ("Device:C", C1U, "PREVGL / VGL"),
    "C21": ("Device:C", C1U, "VCOM"),
    # carrier connector
    "J2": ("Connector_Generic:Conn_02x20_Odd_Even", ("CARRIER J6", "glonass_bms:PinSocket_2x20_P2.54mm_Vertical_Drill1.1mm",
           "BOOMELE", "2.54-2*20P", "C5124634"), "2x20 female, 8.5 mm, onto carrier J6 (bottom side); M2.5 x 12 mm standoffs"),
    "R14": ("Device:R", RES("4.7k", "0402WGF4701TCE", "C25900"), "I2C SCL pull-up"),
    "R15": ("Device:R", RES("4.7k", "0402WGF4701TCE", "C25900"), "I2C SDA pull-up"),
    "R16": ("Device:R", RES("10k", "0402WGF1002TCE", "C25744"), "ALRT pull-up"),
    # test points: bare pads, not in the BOM or the placement file (bottom: bench bring-up; top: probing when stacked)
    "TP1": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point VBUS"),
    "TP2": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point VSYS"),
    "TP3": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point VBAT"),
    "TP4": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point BOOST_OUT"),
    "TP5": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point +5V_OUT"),
    "TP6": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point BOOST_EN"),
    "TP7": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point UV_SENSE"),
    "TP8": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point TS"),
    "TP9": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point CC_SUM"),
    "TP10": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point EN1"),
    "TP11": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point EN2"),
    "TP12": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point GND"),
    "TP13": ("Connector:TestPoint", ("1.0mm", "TestPoint:TestPoint_Pad_D1.0mm", "", "", ""), "Test point GND"),
    "TP14": ("Connector:TestPoint", ("1.5mm top", "TestPoint:TestPoint_Pad_D1.5mm", "", "", ""), "Test point VSYS (top side)"),
    "TP15": ("Connector:TestPoint", ("1.5mm top", "TestPoint:TestPoint_Pad_D1.5mm", "", "", ""), "Test point GND (top side)"),
    "C22": ("Device:C", C10U, "+3V3_DIG at the connector"),
}

# intended netlist (KiCad pin numbers), independent of the drawing
EXPECTED = {
    "VBUS": ["J1.A4", "J1.A9", "J1.B4", "J1.B9", "U1.13", "C1.1", "R5.1", "R6.1", "D5.1", "TP1.1"],
    "GND": ["J1.A1", "J1.A12", "J1.B1", "J1.B12", "J1.SH", "R1.2", "R2.2", "C2.2", "Q1.2", "U1.8", "U1.17", "R7.2",
            "R8.2", "R9.2", "R26.1", "U1.4", "C1.2", "C3.2", "C4.2", "Q2.3", "R13.2", "C6.2", "U4.1", "U4.4", "U4.6",
            "U4.9", "U3.2", "C7.2", "R18.2", "C8.2", "SW1.1", "U5.4", "C9.2", "C10.2", "C11.2", "R22.2", "U6.2",
            "C23.2", "R23.2", "R24.2", "C12.2", "C13.2", "D3.1", "C15.2", "C16.2", "C17.2", "C18.2", "C19.2", "C20.2",
            "C21.2", "J4.8", "J4.17", "J2.11", "J2.21", "J2.28", "J2.37", "J2.39", "C22.2", "D5.2", "U7.4",
            "C25.2", "C26.2", "TP12.1", "TP13.1", "TP15.1"],
    "VSYS": ["U1.10", "U1.11", "C3.1", "SW1.3", "U3.5", "C7.1", "U5.3", "C9.1", "L1.1", "R11.2", "R27.1", "C25.1",
             "TP2.1", "TP14.1"],
    "VBAT": ["U1.2", "U1.3", "C4.1", "R12.1", "U4.3", "U4.2", "C6.1", "TP3.1", "Q4.2", "Q5.2", "R30.1"],
    "BAT_P": ["J3.1", "Q4.3", "Q6.2"],
    "BAT_N": ["J3.2", "U2.6", "C5.2", "Q2.1", "R29.2", "R31.1"],
    "RP_G": ["Q4.1", "Q5.3", "R29.1"],
    "RP_DET": ["Q5.1", "R30.2", "R32.2"],
    "RP_DQ": ["Q6.3", "R32.1"],
    "RP_SNS": ["Q6.1", "R31.2"],
    "DW_VCC": ["R12.2", "U2.5", "C5.1"],
    "PROT_OD": ["U2.1", "Q2.6"],
    "PROT_OC": ["U2.3", "Q2.4"],
    "PROT_D": ["Q2.2", "Q2.5"],
    "DW_CS": ["U2.2", "R13.1"],
    "CC1": ["J1.A5", "R1.1", "R3.1", "U7.3"],
    "CC2": ["J1.B5", "R2.1", "R4.1", "U7.5"],
    "CC_SUM": ["R3.2", "R4.2", "C2.1", "U3.4", "R27.2", "TP9.1"],
    "TMR": ["U1.14", "R26.2"],
    "EN1": ["U3.6", "R5.2", "Q1.1", "U1.6", "TP10.1"],
    "EN2": ["Q1.3", "R6.2", "U1.5", "TP11.1"],
    "ILIM": ["U1.12", "R7.1"],
    "ISET": ["U1.16", "R8.1"],
    "TS": ["U1.1", "R9.1", "TP8.1"],
    "PGOOD_N": ["U1.7", "R10.2", "J2.33"],
    "CHG_N": ["U1.9", "D1.1"],
    "LED_A": ["D1.2", "R11.1"],
    "+3V3_DIG": ["J2.1", "J2.27", "R10.1", "R14.1", "R15.1", "R16.1", "R25.1", "L2.1", "C12.1", "J4.15", "J4.16",
                 "C16.1", "C22.1"],
    "FG_SCL": ["U4.7", "R14.2", "J2.35"],
    "FG_SDA": ["U4.8", "R15.2", "J2.40"],
    "FG_ALRT": ["U4.5", "R28.1"],
    "FG_ALRT_N": ["R28.2", "R16.2", "J2.32"],
    "EN_RAIL": ["SW1.2", "R17.1", "R20.1"],
    "UV_SENSE": ["R17.2", "R18.1", "C8.1", "R19.2", "U3.3", "TP7.1"],
    "BOOST_EN": ["U3.1", "R20.2", "R19.1", "U5.2", "TP6.1"],
    "BOOST_SW": ["L1.2", "U5.5"],
    "BOOST_OUT": ["U5.6", "C10.1", "C11.1", "R21.1", "C24.1", "U6.1", "TP4.1"],
    "+5V_OUT": ["U6.6", "U6.3", "C23.1", "FB1.1", "TP5.1"],
    "+5V_SW": ["FB1.2", "C26.1", "J2.2"],
    "BOOST_FB": ["R21.2", "R22.1", "U5.1", "C24.2"],
    "EPD_GDR": ["J4.2", "Q3.1", "R23.1"],
    "EPD_RESE": ["J4.3", "Q3.2", "R24.1"],
    "EPD_SW": ["L2.2", "Q3.3", "D2.2", "C14.1"],
    "PREVGH": ["D2.1", "C13.1", "J4.21"],
    "CP_N": ["C14.2", "D3.2", "D4.1"],
    "PREVGL": ["D4.2", "C20.1", "J4.23"],
    "EPD_VSH2": ["J4.5", "C15.1"],
    "EPD_VDD": ["J4.18", "C17.1"],
    "EPD_VSH1": ["J4.20", "C18.1"],
    "EPD_VSL": ["J4.22", "C19.1"],
    "EPD_VCOM": ["J4.24", "C21.1"],
    "EPD_BUSY": ["J4.9", "J2.38"],
    "EPD_RST_N": ["J4.10", "J2.36"],
    "EPD_DC": ["J4.11", "J2.30"],
    "EPD_CS_N": ["J4.12", "J2.29", "R25.2"],
    "EPD_SCK": ["J4.13", "J2.34"],
    "EPD_SDA": ["J4.14", "J2.31"],
}
NO_CONNECT = ["J1.A6", "J1.A7", "J1.B6", "J1.B7", "J1.A8", "J1.B8", "U1.15", "U2.4", "U6.4", "U6.5", "U7.1", "U7.2",
              "J4.1", "J4.4", "J4.6", "J4.7", "J4.19"] + \
             ["J2.%d" % n for n in list(range(3, 11)) + list(range(12, 21)) + list(range(22, 27))]
# nets left to KiCad's automatic names (too short a wire for a readable label)
AUTO_NAMED = {"PROT_D", "LED_A", "BOOST_FB", "CP_N", "TMR", "FG_ALRT", "RP_SNS", "RP_DET", "RP_DQ"}
# rails drawn with power symbols: net name -> power library symbol
RAIL_SYM = {"GND": "power:GND", "VBUS": "power:VBUS", "VSYS": "power:VCC", "VBAT": "power:+BATT",
            "+5V_SW": "power:+5V", "+3V3_DIG": "power:+3V3"}

_NS = uuid.UUID(ROOT)
_n = [0]


def U(key=None):
    """Deterministic uuids: symbols by reference (the board links to them), everything else by order."""
    if key is None:
        _n[0] += 1
        key = "item:%d" % _n[0]
    return Q(str(uuid.uuid5(_NS, key)))


def font(size=1.27, bold=False):
    f = ["font", ["size", str(size), str(size)]]
    if bold:
        f.append(["bold", "yes"])
    return f


def eff(size=1.27, justify=None, bold=False):
    e = ["effects", font(size, bold)]
    if justify:
        e.append(["justify"] + justify.split())
    return e


def prop(name, value, x, y, ang=0, justify=None, hide=False, size=1.27):
    p = ["property", Q(name), Q(value), ["at", f"{x:g}", f"{y:g}", str(ang)]]
    if hide:
        p.append(["hide", "yes"])
    p += [["show_name", "no"], ["do_not_autoplace", "no"], eff(size, justify)]
    return p


# ---------------------------------------------------------------- symbol libraries
_libcache = {}


def load_lib(path):
    if path not in _libcache:
        _libcache[path] = parse(open(path, encoding="utf-8").read())[0]
    return _libcache[path]


def lib_symbol(lib_id):
    lib, name = lib_id.split(":")
    root = load_lib(PROJLIB if lib == "glonass_bms" else os.path.join(SYSLIB, lib + ".kicad_sym"))
    sym = next(copy.deepcopy(s) for s in find(root, "symbol") if s[1] == name)
    ext = find1(sym, "extends")
    if ext is not None:                       # flatten a derived symbol, as KiCad does in a sheet cache
        parent = lib_symbol(f"{lib}:{ext[1]}")
        pname = str(ext[1])
        child = {p[1]: p for p in find(sym, "property")}
        flat = [sym[0], Q(name)]
        for e in parent[2:]:
            if isinstance(e, list) and e[0] == "property":
                flat.append(child.pop(e[1], e))
            elif isinstance(e, list) and e[0] == "symbol":
                sub = copy.deepcopy(e)
                sub[1] = Q(str(sub[1]).replace(pname.split(":")[-1], name, 1))
                flat.append(sub)
            else:
                flat.append(e)
        for p in child.values():
            flat.insert(2, p)
        sym = flat
    return sym


def pins_of(sym):
    out = {}
    for sub in find(sym, "symbol"):
        for p in find(sub, "pin"):
            at = find1(p, "at")
            out[str(find1(p, "number")[1])] = (float(at[1]), float(at[2]), int(float(at[3])))
    return out


ROT = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}


def pin_xy(lib_id, num, x, y, rot):
    """Sheet position of a pin: lib y is up, sheet y is down, rotation counter-clockwise on screen."""
    px, py, _ = pins_of(lib_symbol(lib_id))[num]
    vx, vy = px, -py
    c, s = ROT[rot]
    return round(x + vx * c + vy * s, 3), round(y - vx * s + vy * c, 3)


def pin_dir(lib_id, num, rot):
    """Unit vector pointing away from the symbol body at that pin (sheet coordinates)."""
    _, _, ang = pins_of(lib_symbol(lib_id))[num]
    # the pin graphic runs from the connection point towards the body along `ang` (lib coords, y up)
    bx, by = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}[ang]
    vx, vy = -bx, by                          # outwards, sheet y down
    c, s = ROT[rot]
    return (round(vx * c + vy * s), round(-vx * s + vy * c))


# ---------------------------------------------------------------- sheet builder
class Sheet:
    def __init__(self):
        self.items = []
        self.used = {}
        self.npwr = 0
        self.pos = {}

    def symbol(self, lib_id, ref, x, y, rot, fields, pins, in_bom=True, on_board=True, in_pos=None):
        self.used[lib_id] = True
        in_pos = on_board if in_pos is None else in_pos
        s = ["symbol", ["lib_id", Q(lib_id)], ["at", f"{x:g}", f"{y:g}", str(rot)], ["unit", "1"], ["body_style", "1"],
             ["exclude_from_sim", "no"], ["in_bom", "yes" if in_bom else "no"], ["on_board", "yes" if on_board else "no"],
             ["in_pos_files", "yes" if in_pos else "no"], ["dnp", "no"], ["uuid", U("symbol:" + ref)]]
        s += fields
        for n in pins:
            s.append(["pin", Q(n), ["uuid", U("pin:%s:%s" % (ref, n))]])
        s.append(["instances", ["project", Q(PROJ), ["path", Q("/" + ROOT), ["reference", Q(ref)], ["unit", "1"]]]])
        self.items.append(s)

    def part(self, ref, x, y, rot=0, ref_at=None, val_at=None):
        lib_id, (val, fp, mfr, mpn, lcsc), descr = PARTS[ref]
        self.pos[ref] = (x, y, rot)
        two = lib_id in ("Device:C", "Device:L", "Device:R", "Device:Thermistor_NTC", "Device:FerriteBead")
        if ref_at is None:
            if two and rot == 0:                 # vertical: text right of the body
                ref_at, val_at = (x + 1.905, y - 1.27, 0, "left"), (x + 1.905, y + 1.27, 0, "left")
            elif two:                            # horizontal: text above and below
                ref_at, val_at = (x, y - 2.286, 90, None), (x, y + 2.286, 90, None)
            else:
                raise ValueError("field positions needed for " + ref)
        if rot in (90, 270):                     # field angles are relative to the symbol
            ref_at = (ref_at[0], ref_at[1], 90, ref_at[3]); val_at = (val_at[0], val_at[1], 90, val_at[3])
        fr = prop("Reference", ref, ref_at[0], ref_at[1], ref_at[2], ref_at[3])
        fv = prop("Value", val, val_at[0], val_at[1], val_at[2], val_at[3])
        fields = [fr, fv, prop("Footprint", fp, x, y, 0, hide=True), prop("Datasheet", "~", x, y, 0, hide=True),
                  prop("Description", descr, x, y, 0, hide=True), prop("MFR", mfr, x, y, 0, hide=True),
                  prop("MPN", mpn, x, y, 0, hide=True), prop("LCSC", lcsc, x, y, 0, hide=True)]
        tp = ref.startswith("TP")                # bare pads: not in the BOM or the placement file
        self.symbol(lib_id, ref, x, y, rot, fields, sorted(pins_of(lib_symbol(lib_id))), in_bom=not tp, in_pos=not tp)

    def power(self, net, x, y, rot=None):
        """Power symbol for a rail (or GND) whose pin sits at (x, y); rails point up, GND down."""
        self.npwr += 1
        lib_id = RAIL_SYM[net] if net != "PWR_FLAG" else "power:PWR_FLAG"
        ref = f"#PWR{self.npwr:03d}" if net != "PWR_FLAG" else f"#FLG{self.npwr:03d}"
        rot = rot or 0
        if net == "GND":
            fields = [prop("Reference", ref, x, y + 6.35, 0, hide=True), prop("Value", "GND", x, y + 3.81, 0, hide=True)]
        elif net == "PWR_FLAG":
            fields = [prop("Reference", ref, x, y - 1.905, 0, hide=True), prop("Value", "PWR_FLAG", x, y - 3.81, 0)]
        elif rot == 90:        # points left: value beyond the arrow, read horizontally
            fields = [prop("Reference", ref, x, y, 0, hide=True), prop("Value", net, x - 3.81, y, 270, "right")]
        elif rot == 270:       # points right
            fields = [prop("Reference", ref, x, y, 0, hide=True), prop("Value", net, x + 3.81, y, 90, "left")]
        elif rot == 180:       # points down
            fields = [prop("Reference", ref, x, y, 0, hide=True), prop("Value", net, x, y + 3.556, 0)]
        else:
            fields = [prop("Reference", ref, x, y + 3.81, 0, hide=True), prop("Value", net, x, y - 3.556, 0)]
        fields += [prop("Footprint", "", x, y, 0, hide=True), prop("Datasheet", "", x, y, 0, hide=True),
                   prop("Description", "", x, y, 0, hide=True)]
        self.symbol(lib_id, ref, x, y, rot, fields, ["1"], in_bom=False, on_board=False)

    def flag(self, x, y):
        self.power("PWR_FLAG", x, y)

    def wire(self, *pts):
        pts = [(round(x, 4), round(y, 4)) for x, y in pts]
        for (a, b), (c, d) in zip(pts, pts[1:]):
            if abs(a - c) < 1e-6 and abs(b - d) < 1e-6:
                continue
            self.items.append(["wire", ["pts", ["xy", f"{a:g}", f"{b:g}"], ["xy", f"{c:g}", f"{d:g}"]],
                               ["stroke", ["width", "0"], ["type", "default"]], ["uuid", U()]])

    def junction(self, x, y):
        self.items.append(["junction", ["at", f"{x:g}", f"{y:g}"], ["diameter", "0"], ["color", "0", "0", "0", "0"], ["uuid", U()]])

    def label(self, name, x, y, ang=0):
        just = {0: "left bottom", 180: "right bottom", 90: "left bottom", 270: "right bottom"}[ang]
        self.items.append(["label", Q(name), ["at", f"{x:g}", f"{y:g}", str(ang)], eff(1.27, just), ["uuid", U()]])

    def nc(self, x, y):
        self.items.append(["no_connect", ["at", f"{x:g}", f"{y:g}"], ["uuid", U()]])

    def text(self, s, x, y, size=1.27, bold=False):
        assert '"' not in s and "\n" not in s
        self.items.append(["text", Q(s), ["exclude_from_sim", "no"], ["at", f"{x:g}", f"{y:g}", "0"],
                           eff(size, "left top", bold=bold), ["uuid", U()]])

    def title(self, s, x, y):
        self.text(s, x, y, 1.8, bold=True)

    # ---- helpers working on placed parts
    def P(self, ref, num):
        lib_id = PARTS[ref][0]
        x, y, rot = self.pos[ref]
        return pin_xy(lib_id, num, x, y, rot)

    def D(self, ref, num):
        lib_id = PARTS[ref][0]
        return pin_dir(lib_id, num, self.pos[ref][2])

    def end(self, ref, num, length=2.54):
        (x, y), (dx, dy) = self.P(ref, num), self.D(ref, num)
        return round(x + dx * length, 3), round(y + dy * length, 3)

    def stub(self, ref, num, what, length=2.54):
        """Wire out of a pin along its direction, ending in a label, a rail symbol or a no-connect."""
        a = self.P(ref, num)
        if what == "NC":
            self.nc(*a)
            return a
        if what in RAIL_SYM and length == 0:
            self.power(what, *a)
            return a
        b = self.end(ref, num, length)
        self.wire(a, b)
        dx, dy = self.D(ref, num)
        if what in RAIL_SYM:
            self.power(what, *b)
        else:
            self.label(what, b[0], b[1], 180 if dx < 0 else 0)
        return b


def build():
    sh = Sheet()
    P, W, L, J = sh.P, sh.wire, sh.label, sh.junction

    # ================================================================ A: USB-C input (x 15..110, y 22..118)
    sh.title("USB-C CHARGING INPUT", 17.78, 22.86)
    sh.part("J1", 33.02, 66.04, 0, ref_at=(25.4, 39.37, 0, "left"), val_at=(25.4, 41.91, 0, "left"))
    for n in ("A4", "A9", "B4", "B9"):
        pass
    sh.stub("J1", "A4", "VBUS", 5.08)                       # VBUS pins share one point in the symbol
    sh.stub("J1", "A5", "CC1", 5.08)
    sh.stub("J1", "B5", "CC2", 5.08)
    for n in ("A6", "B6", "A7", "B7", "A8", "B8"):
        sh.stub("J1", n, "NC")
    sh.stub("J1", "A1", "GND", 0)
    sh.stub("J1", "SH", "GND", 0)
    # Rd and the CC average
    x1, x2 = 68.58, 81.28
    y1, y2 = 48.26, 73.66
    L("CC1", 60.96, y1, 0); W((60.96, y1), (x1, y1))
    sh.part("R1", x1, y1 + 7.62); W((x1, y1), P("R1", "1")); sh.stub("R1", "2", "GND", 0); J(x1, y1)
    sh.part("R3", x1 + 7.62, y1, 90); W((x1, y1), P("R3", "1"))
    L("CC2", 60.96, y2, 0); W((60.96, y2), (x1, y2))
    sh.part("R2", x1, y2 + 7.62); W((x1, y2), P("R2", "1")); sh.stub("R2", "2", "GND", 0); J(x1, y2)
    sh.part("R4", x1 + 7.62, y2, 90); W((x1, y2), P("R4", "1"))
    xs = 93.98
    ym = (y1 + y2) / 2
    W(P("R3", "2"), (xs, y1), (xs, y2), P("R4", "2"))
    W((xs, ym), (xs + 7.62, ym)); J(xs, ym)
    sh.part("C2", xs + 7.62, ym + 3.81); J(xs + 7.62, ym); W((xs + 7.62, ym), (xs + 12.7, ym)); L("CC_SUM", xs + 12.7, ym, 0)
    sh.stub("C2", "2", "GND", 0)
    sh.part("R27", xs + 10.16, ym - 6.35); W(P("R27", "2"), (xs + 10.16, ym)); J(xs + 10.16, ym)
    sh.stub("R27", "1", "VSYS", 0)
    # ESD at the receptacle: D5 on VBUS, U7 on CC1 / CC2
    dx5, dy5 = 58.42, 35.56
    sh.part("D5", dx5, dy5, 270, ref_at=(dx5 + 2.54, dy5 - 1.27, 0, "left"), val_at=(dx5 + 2.54, dy5 + 1.27, 0, "left"))
    sh.stub("D5", "1", "VBUS", 0)
    sh.stub("D5", "2", "GND", 0)
    ux7, uy7 = 96.52, 83.82
    sh.part("U7", ux7, uy7, 0, ref_at=(ux7 - 5.08, uy7 - 5.08, 0, "left"), val_at=(ux7 + 2.54, uy7 + 5.08, 0, "left"))
    sh.stub("U7", "3", "CC1", 2.54)
    sh.stub("U7", "5", "CC2", 2.54)
    sh.stub("U7", "4", "GND", 0)
    sh.stub("U7", "1", "NC"); sh.stub("U7", "2", "NC")
    sh.text("Sink only: R1 / R2 are the 5.1k Rd. R3 / R4 average the two CC lines and R27 adds a small", 17.78, 96.52)
    sh.text("offset, so U3B (block D) trips at about 0.68 V on the active CC line: a source offering 1.5 A", 17.78, 100.33)
    sh.text("or 3 A (0.70 V and up). The charger then takes 1.34 A, else it stays in USB500 mode (500 mA,", 17.78, 104.14)
    sh.text("input-voltage limit at 4.5 V). D+ / D- unused. ESD: D5 on VBUS, U7 on CC1 / CC2, at J1.", 17.78, 107.95)

    # ================================================================ B: charger (x 115..215)
    sh.title("CHARGER WITH POWER PATH", 119.38, 22.86)
    ux, uy = 167.64, 60.96
    sh.part("U1", ux, uy, 0, ref_at=(ux + 3.81, uy - 17.78, 0, "left"), val_at=(ux + 3.81, uy - 20.32, 0, "left"))
    sh.stub("U1", "13", "VBUS", 0)
    sh.stub("U1", "8", "GND", 0)
    sh.stub("U1", "15", "NC")
    a = P("U1", "4"); W(a, (a[0] - 2.54, a[1])); sh.power("GND", a[0] - 2.54, a[1], 270)   # CE low = charging enabled
    # TMR: R26 to ground, past the EN1 / EN2 labels
    a = P("U1", "14"); sh.part("R26", a[0] - 19.05, a[1], 90); W(a, P("R26", "2"))
    b = P("R26", "1"); W(b, (b[0] - 2.54, b[1])); sh.power("GND", b[0] - 2.54, b[1], 270)
    sh.stub("U1", "6", "EN1", 5.08); sh.stub("U1", "5", "EN2", 5.08)
    # ILIM / ISET to ground on the left
    a = P("U1", "12"); xi = a[0] - 12.7
    W(a, (xi, a[1])); L("ILIM", a[0] - 2.54, a[1], 180); sh.part("R7", xi, a[1] + 3.81); sh.stub("R7", "2", "GND", 0)
    a = P("U1", "16"); xs_ = a[0] - 5.08
    W(a, (xs_, a[1])); L("ISET", a[0] - 0.635, a[1], 180); sh.part("R8", xs_, a[1] + 3.81); sh.stub("R8", "2", "GND", 0)
    # right side
    sh.stub("U1", "10", "VSYS", 7.62)
    sh.stub("U1", "2", "VBAT", 7.62)
    a = P("U1", "1"); L("TS", a[0] + 0.635, a[1], 0)
    # NTC: fields above the body (the symbol's diagonal and the PGOOD_N label are below); justify flips with rot 90
    sh.part("R9", a[0] + 7.62, a[1], 90, ref_at=(a[0] + 6.35, a[1] - 2.54, 0, "left"), val_at=(a[0] + 8.89, a[1] - 2.54, 0, "right")); W(a, P("R9", "1")); b = P("R9", "2"); W(b, (b[0] + 2.54, b[1])); sh.power("GND", b[0] + 2.54, b[1], 90)
    a = P("U1", "7"); xp = a[0] + 20.32
    W(a, (xp, a[1])); L("PGOOD_N", a[0] + 5.08, a[1], 0)
    sh.part("R10", xp, a[1] - 3.81); sh.stub("R10", "1", "+3V3_DIG", 0)
    a = P("U1", "9"); xc = a[0] + 2.54; yc = a[1] + 12.7
    W(a, (xc, a[1]), (xc, yc)); L("CHG_N", xc, yc - 7.62, 0)
    sh.part("D1", xc + 6.35, yc, 0, ref_at=(xc + 6.35, yc - 3.81, 0, None), val_at=(xc + 6.35, yc + 3.81, 0, None))
    W((xc, yc), P("D1", "1"))
    sh.part("R11", xc + 16.51, yc, 90); W(P("D1", "2"), P("R11", "1")); sh.stub("R11", "2", "VSYS", 2.54)
    # decoupling, beside the pins they serve
    for ref, net, x in (("C1", "VBUS", 149.86), ("C3", "VSYS", 193.04), ("C4", "VBAT", 207.01)):
        y0 = 30.48
        sh.part(ref, x, y0 + 3.81); sh.stub(ref, "1", net, 0); sh.stub(ref, "2", "GND", 0)
    # EN2 = not EN1
    qx, qy = 134.62, 99.06
    sh.part("Q1", qx, qy, 0, ref_at=(qx + 5.08, qy - 1.27, 0, "left"), val_at=(qx + 5.08, qy + 1.27, 0, "left"))
    g = P("Q1", "1"); W(g, (g[0] - 7.62, g[1])); L("EN1", g[0] - 7.62, g[1], 180)
    sh.part("R5", g[0] - 3.81, g[1] - 6.35); W(P("R5", "2"), (g[0] - 3.81, g[1])); J(g[0] - 3.81, g[1]); sh.stub("R5", "1", "VBUS", 0)
    d = P("Q1", "3"); W(d, (d[0], d[1] - 3.81), (d[0] + 7.62, d[1] - 3.81)); L("EN2", d[0] + 7.62, d[1] - 3.81, 0)
    sh.part("R6", d[0], d[1] - 10.16); W(P("R6", "2"), (d[0], d[1] - 3.81)); J(d[0], d[1] - 3.81); sh.stub("R6", "1", "VBUS", 0)
    sh.stub("Q1", "2", "GND", 0)
    sh.text("ICHG = 890 / R8 = 1.0 A (lower R8 for cells under 2 Ah).", 119.38, 108.58)
    sh.text("IIN = 1610 / R7 = 1.34 A (1.43 A max) when EN2 = 1; OUT is held at 4.4 V max.", 119.38, 112.39)
    sh.text("R9 is a 10k NTC on the board: charging pauses below about 0 C and above 50 C.", 119.38, 116.2)
    sh.text("R26: safety timers 9.5 h (fast charge) and 57 min (precharge).", 119.38, 120.01)

    # ================================================================ C: battery, protection, gauge (x 220..330)
    sh.title("BATTERY, PROTECTION, FUEL GAUGE", 223.52, 22.86)
    jx, jy = 317.5, 45.72
    sh.part("J3", jx, jy, 0, ref_at=(jx + 2.54, jy - 1.27, 0, "left"), val_at=(jx + 2.54, jy + 3.81, 0, "left"))
    sh.stub("J3", "2", "BAT_N", 7.62)
    # reverse-polarity protection, in line with J3 pin 1: BAT_P -> Q4 (drain right, source left, gate up) -> VBAT
    sh.part("Q4", 287.02, 43.18, 270, ref_at=(288.925, 36.83, 0, "left"), val_at=(288.925, 39.37, 0, "left"))
    d4, s4, g4 = P("Q4", "3"), P("Q4", "2"), P("Q4", "1")
    assert d4[1] == jy and s4[1] == jy and g4[1] < jy and d4[0] > s4[0], ("Q4 orientation", d4, s4, g4)
    W(d4, P("J3", "1")); L("BAT_P", d4[0] + 2.27, jy, 0)
    jv = (271.78, jy)                                       # Q4 source, Q5 source, the rail
    W(s4, jv); J(*jv); sh.power("VBAT", jv[0], jv[1], 180)
    sh.part("Q5", 269.24, 38.1, 0, ref_at=(274.32, 36.83, 0, "left"), val_at=(274.32, 39.37, 0, "left"))
    d5, s5, g5 = P("Q5", "3"), P("Q5", "2"), P("Q5", "1")
    assert s5[0] == jv[0] and d5[0] == jv[0] and s5[1] < jy, ("Q5 orientation", d5, s5)
    W(s5, jv)
    jg = (g4[0], d5[1])                                     # RP_G: Q4 gate, Q5 drain, R29
    W(g4, jg); W(d5, jg); J(*jg)
    sh.part("R29", 299.72, jg[1] + 3.81)                     # pin 1 up (RP_G), pin 2 down (BAT_N)
    W(jg, P("R29", "1")); sh.stub("R29", "2", "BAT_N", 2.54)
    L("RP_G", jg[0] + 2.54, jg[1], 0)
    jd = (g5[0] - 2.54, g5[1])                              # RP_DET: Q5 gate, R30, R32
    W(g5, jd); J(*jd)
    sh.part("R30", jd[0], jd[1] - 3.81, ref_at=(jd[0] + 1.905, jd[1] - 5.08, 0, "left"),
            val_at=(jd[0] + 1.905, jd[1] - 2.54, 0, "left"))   # pin 1 up (VBAT), pin 2 down (RP_DET)
    sh.stub("R30", "1", "VBAT", 0)
    sh.part("R32", jd[0] - 3.81, jd[1], 90)                  # pin 1 left (Q6 drain), pin 2 right (RP_DET)
    sh.part("Q6", 251.46, 43.18, 0, ref_at=(256.54, 43.18, 0, "left"), val_at=(256.54, 45.72, 0, "left"))
    assert P("R30", "2") == jd and P("R32", "2") == jd and P("R32", "1") == P("Q6", "3"), \
        ("RP_DET node", P("R30", "2"), P("R32", "2"), P("R32", "1"), P("Q6", "3"), jd)
    sh.stub("Q6", "2", "BAT_P", 2.54)
    g6 = P("Q6", "1")
    sh.part("R31", g6[0] - 3.81, g6[1], 90)                  # pin 1 left (BAT_N), pin 2 right (Q6 gate)
    assert P("R31", "2") == g6, ("R31 / Q6 gate", P("R31", "2"), g6)
    sh.stub("R31", "1", "BAT_N", 2.54)
    sh.text("+ = pin 1. R29 holds Q4 on; it conducts both ways.", 266.7, 52.07)
    sh.text("A reversed cell turns Q6 on, and Q5 turns Q4 off.", 266.7, 55.88)
    # DW01A + FS8205A
    dx_, dy_ = 264.16, 66.04
    sh.part("U2", dx_, dy_, 0, ref_at=(dx_ - 7.62, dy_ - 6.35, 0, "left"), val_at=(dx_ + 2.54, dy_ - 6.35, 0, "left"))
    a = P("U2", "5")
    xr12, xc5 = a[0] - 5.08, a[0] - 15.24
    W(a, (xc5, a[1]))
    sh.part("R12", xr12, a[1] - 3.81, ref_at=(xr12 + 1.905, a[1] - 5.08, 0, "left"), val_at=(xr12 + 1.905, a[1] - 2.54, 0, "left"))
    J(xr12, a[1]); sh.stub("R12", "1", "VBAT", 0)
    sh.part("C5", xc5, a[1] + 3.81, ref_at=(xc5 - 1.905, a[1] + 2.54, 0, "right"), val_at=(xc5 - 1.905, a[1] + 5.08, 0, "right"))
    sh.stub("C5", "2", "BAT_N", 2.54)
    L("DW_VCC", xr12 - 1.27, a[1], 180)
    sh.stub("U2", "6", "BAT_N", 2.54)
    sh.stub("U2", "4", "NC")
    sh.stub("U2", "1", "PROT_OD", 5.08)
    sh.stub("U2", "3", "PROT_OC", 2.54)
    a = P("U2", "2"); L("DW_CS", a[0] + 0.635, a[1], 0); sh.part("R13", a[0] + 10.16, a[1], 90); W(a, P("R13", "1"))
    b = P("R13", "2"); W(b, (b[0] + 2.54, b[1])); sh.power("GND", b[0] + 2.54, b[1], 90)
    qx2, qy2 = 254.0, 96.52
    sh.part("Q2", qx2, qy2, 0, ref_at=(qx2 + 6.35, qy2 - 8.89, 0, "left"), val_at=(qx2 + 6.35, qy2 + 10.16, 0, "left"))
    sh.stub("Q2", "6", "PROT_OD", 5.08)
    sh.stub("Q2", "4", "PROT_OC", 5.08)
    W(P("Q2", "2"), (P("Q2", "2")[0], P("Q2", "2")[1] - 2.54), (P("Q2", "5")[0], P("Q2", "5")[1] - 2.54), P("Q2", "5"))
    sh.stub("Q2", "1", "BAT_N", 5.08)
    sh.stub("Q2", "3", "GND", 0)
    sh.text("Q2 opens the cell's minus lead; GND of the whole board is P- (Q2 S2).", 223.52, 113.03)
    # MAX17048
    gx, gy = 302.26, 81.28
    sh.part("U4", gx, gy, 0, ref_at=(gx - 7.62, gy - 8.89, 0, "left"), val_at=(gx + 1.27, gy - 8.89, 0, "left"))
    v = P("U4", "3"); c_ = P("U4", "2")
    W(v, (v[0] - 5.08, v[1]), (c_[0] - 5.08, c_[1]), c_); J(v[0] - 5.08, v[1])
    W((v[0] - 5.08, v[1]), (v[0] - 13.97, v[1])); sh.power("VBAT", v[0] - 13.97, v[1])
    sh.part("C6", v[0] - 8.89, v[1] + 3.81, ref_at=(v[0] - 10.795, v[1] + 2.54, 0, "right"),
            val_at=(v[0] - 10.795, v[1] + 5.08, 0, "right"))
    J(v[0] - 8.89, v[1]); sh.stub("C6", "2", "GND", 0)
    q = P("U4", "6"); t = P("U4", "1")
    W(q, (q[0] - 2.54, q[1]), (t[0] - 2.54, t[1]), t); J(q[0] - 2.54, t[1]); sh.power("GND", t[0] - 2.54, t[1])
    sh.stub("U4", "4", "GND", 0); sh.stub("U4", "9", "GND", 0)
    sh.stub("U4", "8", "FG_SDA", 5.08); sh.stub("U4", "7", "FG_SCL", 5.08)
    a = P("U4", "5"); sh.part("R28", a[0] + 7.62, a[1], 90); W(a, P("R28", "1"))
    sh.stub("R28", "2", "FG_ALRT_N", 2.54)
    sh.text("U4 sees the pack voltage; I2C address 0x36.", 279.4, 95.25)
    sh.text("R28: ALRT is open drain; 1k limits a driven PA3.", 279.4, 99.06)

    # ================================================================ G: carrier connector (x 335..410)
    sh.title("CARRIER J6 (2x20)", 338.455, 22.86)
    cx, cy = 368.3, 63.5
    sh.part("J2", cx, cy, 0, ref_at=(cx + 1.27, cy - 25.4, 0, None), val_at=(cx + 1.27, cy + 27.94, 0, None))
    nets = {}
    for net, pins in EXPECTED.items():
        for p in pins:
            if p.startswith("J2."):
                nets[int(p[3:])] = net
    for n in range(1, 41):
        pin = str(n)
        if n in nets:
            net = nets[n]
            if net in ("GND",):
                a = sh.stub("J2", pin, "GND", 0) if False else None
                a = P("J2", pin); b = sh.end("J2", pin, 2.54); W(a, b)
                sh.power("GND", *b, 90 if n % 2 == 0 else 270)
            elif net in RAIL_SYM:
                a = P("J2", pin); b = sh.end("J2", pin, 2.54); W(a, b)
                sh.power(net, *b, 270 if n % 2 == 0 else 90)
            else:
                sh.stub("J2", pin, net, 2.54)
        else:
            sh.stub("J2", pin, "NC")
    sh.text("Odd pins: FPGA I/O unused here (3-25).", 338.455, 95.25)
    sh.text("EPD lines = today's breakout wiring:", 338.455, 99.06)
    sh.text("PA0 CS, PA1 D/C, PA2 SDA (USART2 TX),", 338.455, 102.87)
    sh.text("PB5 SCK (USART2 CK), PB7 RST, PB10 BUSY.", 338.455, 106.68)
    sh.text("PB6 / PB11 bit-banged I2C, PA3 ALRT, PB4 PGOOD.", 338.455, 110.49)
    # pull-ups and the 3V3 bulk cap
    py0 = 128.27
    for i, (ref, net) in enumerate((("R14", "FG_SCL"), ("R15", "FG_SDA"), ("R16", "FG_ALRT_N"), ("R25", "EPD_CS_N"))):
        x = 345.44 + i * 12.7
        sh.part(ref, x, py0)
        sh.stub(ref, "1", "+3V3_DIG", 0)
        b = sh.end(ref, "2", 2.54); W(P(ref, "2"), b); L(net, b[0], b[1], 270)
    sh.part("C22", 396.24, py0); sh.stub("C22", "1", "+3V3_DIG", 0); sh.stub("C22", "2", "GND", 0)
    sh.flag(406.4, 116.84); W((406.4, 116.84), (406.4, 119.38)); sh.power("+3V3_DIG", 406.4, 119.38, 180)

    # ================================================================ D: power switch + cut-off (x 15..110, y 128..)
    sh.title("POWER SWITCH, LOW-BATTERY CUT-OFF, CURRENT FLAG", 17.78, 128.27)
    sx, sy = 25.4, 157.48
    sh.part("SW1", sx, sy, 180, ref_at=(sx, sy - 5.08, 0, None), val_at=(sx, sy + 6.35, 0, None))
    sh.stub("SW1", "3", "VSYS", 2.54)
    a = P("SW1", "1"); b = (a[0] - 2.54, a[1]); W(a, b); sh.power("GND", b[0], b[1])
    rail_y = 139.7
    com = P("SW1", "2")
    xr = com[0] + 5.08
    xo = 100.33
    W(com, (xr, com[1]), (xr, rail_y), (xo, rail_y)); L("EN_RAIL", xr + 2.54, rail_y, 0)
    xd = 40.64
    node = (xd, 160.02)
    sh.part("R17", xd, rail_y + 8.89); W((xd, rail_y), P("R17", "1")); J(xd, rail_y)
    W(P("R17", "2"), node); L("UV_SENSE", xd, (P("R17", "2")[1] + node[1]) / 2, 0)
    sh.part("R18", xd, node[1] + 6.35); W(node, P("R18", "1")); sh.stub("R18", "2", "GND", 0)
    sh.part("U3", 81.28, 162.56, 0, ref_at=(71.12, 175.26, 0, "left"), val_at=(71.12, 177.8, 0, "left"))
    ina = P("U3", "3")
    W(node, ina); J(*node)
    xcap = 48.26
    sh.part("C8", xcap, node[1] + 3.81); J(xcap, node[1]); sh.stub("C8", "2", "GND", 0)
    xh = 58.42
    sh.part("R19", xh, node[1] - 3.81); J(xh, node[1])
    W(P("R19", "1"), (xh, node[1] - 10.16)); L("BOOST_EN", xh, node[1] - 10.16, 0)
    outa = P("U3", "1")
    W(outa, (xo + 5.08, outa[1])); L("BOOST_EN", xo + 5.08, outa[1], 0)
    sh.part("R20", xo, rail_y + 8.89, ref_at=(xo + 1.905, rail_y + 7.62, 0, "left"), val_at=(xo + 1.905, rail_y + 10.16, 0, "left"))
    W((xo, rail_y), P("R20", "1")); W(P("R20", "2"), (xo, outa[1])); J(xo, outa[1])
    sh.stub("U3", "5", "VSYS", 0)
    sh.stub("U3", "2", "GND", 0)
    sh.part("C7", 90.17, 152.4, ref_at=(88.265, 151.13, 0, "right"), val_at=(88.265, 153.67, 0, "right"))
    sh.stub("C7", "1", "VSYS", 0); sh.stub("C7", "2", "GND", 0)
    sh.stub("U3", "4", "CC_SUM", 2.54)
    sh.stub("U3", "6", "EN1", 7.62)
    sh.text("SW1 on: EN_RAIL = VSYS. U3A releases BOOST_EN above 3.59 V and pulls it low below 3.17 V", 17.78, 190.5)
    sh.text("(R17 / R18 / R19 with the 400 mV reference), so an empty cell stays off until it is charged or", 17.78, 194.31)
    sh.text("USB is plugged in (VSYS = 4.4 V). U3B: CC_SUM above 0.4 V pulls EN1 low (1.5 A / 3 A source).", 17.78, 198.12)

    # ================================================================ E: 5 V boost (x 115..215)
    sh.title("5 V BOOST TO THE CARRIER", 119.38, 128.27)
    bx, by = 149.86, 165.1
    sh.part("U5", bx, by, 0, ref_at=(bx - 7.62, by - 10.16, 0, "left"), val_at=(bx - 7.62, by + 12.7, 0, "left"))
    vin = P("U5", "3"); sw = P("U5", "5")
    ytop = vin[1] - 20.32
    W(vin, (vin[0] - 5.08, vin[1]), (vin[0] - 5.08, ytop))
    sh.part("L1", (vin[0] - 5.08 + sw[0] + 5.08) / 2, ytop, 90, ref_at=((vin[0] + sw[0]) / 2, ytop - 2.54, 0, None),
            val_at=((vin[0] + sw[0]) / 2, ytop + 2.54, 0, None))
    l1a, l1b = P("L1", "1"), P("L1", "2")
    W((vin[0] - 5.08, ytop), l1a); W(l1b, (sw[0] + 5.08, ytop), (sw[0] + 5.08, sw[1]), sw); L("BOOST_SW", sw[0] + 5.08, (ytop + sw[1]) / 2, 0)
    W((vin[0] - 5.08, ytop), (vin[0] - 15.24, ytop)); J(vin[0] - 5.08, ytop)
    sh.power("VSYS", vin[0] - 15.24, ytop)
    sh.part("C9", vin[0] - 12.7, ytop + 6.35); W((vin[0] - 12.7, ytop), P("C9", "1")); J(vin[0] - 12.7, ytop)
    sh.stub("C9", "2", "GND", 0)
    xl = vin[0] + 1.27                           # C25 at L1's input (between the VIN tap and L1)
    sh.part("C25", xl, ytop + 5.08); W((xl, ytop), P("C25", "1")); J(xl, ytop)
    sh.stub("C25", "2", "GND", 0)
    sh.stub("U5", "2", "BOOST_EN", 5.08)
    sh.stub("U5", "4", "GND", 0)
    vo = P("U5", "6"); fb = P("U5", "1")
    xo2 = vo[0] + 12.7
    xend = xo2 + 40.64
    W(vo, (xend, vo[1])); L("BOOST_OUT", xend, vo[1], 0)
    sh.part("R21", xo2, vo[1] + 5.08, ref_at=(xo2 - 1.905, vo[1] + 3.81, 0, "right"), val_at=(xo2 - 1.905, vo[1] + 6.35, 0, "right"))
    W((xo2, vo[1]), P("R21", "1")); J(xo2, vo[1])
    nfb = (xo2, P("R21", "2")[1] + 1.27)
    W(P("R21", "2"), nfb, (fb[0], nfb[1]) if False else nfb)
    W(fb, (fb[0] + 2.54, fb[1]), (fb[0] + 2.54, nfb[1]), nfb); J(*nfb)
    sh.part("R22", xo2, nfb[1] + 5.08); W(nfb, P("R22", "1")); sh.stub("R22", "2", "GND", 0)
    # C24 across R21 (feed-forward)
    xff = xo2 + 7.62
    sh.part("C24", xff, vo[1] + 5.08); W((xff, vo[1]), P("C24", "1")); J(xff, vo[1])
    W(P("C24", "2"), (xff, nfb[1]), nfb)
    for i, ref in enumerate(("C10", "C11")):
        x = xo2 + 20.32 + i * 12.7
        sh.part(ref, x, vo[1] + 5.08); W((x, vo[1]), P(ref, "1")); J(x, vo[1]); sh.stub(ref, "2", "GND", 0)
    sh.text("VOUT = 0.595 V x (1 + R21 / R22) = 4.85 V; C24 puts the feed-forward zero at 1 kHz.", 119.38, 190.5)
    sh.text("Disabled, U5 disconnects VOUT from VIN, so SW1 off really is off. BOOST_OUT goes to the", 119.38, 194.31)
    sh.text("carrier through the ideal diode U6 (block H).", 119.38, 198.12)

    # ================================================================ F: e-paper (x 220..330, y 128..)
    sh.title("E-PAPER (GDEY027T91 2.7 IN, 24-PIN FPC)", 223.52, 128.27)
    ex, ey = 309.88, 175.26
    sh.part("J4", ex, ey, 0, ref_at=(ex + 1.27, ey - 31.75, 0, None), val_at=(ex + 1.27, ey + 33.02, 0, None))
    jnet = {}
    for net, pins in EXPECTED.items():
        for p in pins:
            if p.startswith("J4."):
                jnet[int(p[3:])] = net
    for n in range(1, 25):
        pin = str(n)
        net = jnet.get(n)
        if net is None:
            sh.stub("J4", pin, "NC")
        elif net == "GND":
            a = P("J4", pin); b = sh.end("J4", pin, 2.54); W(a, b); sh.power("GND", b[0], b[1], 270)
        elif net == "+3V3_DIG":
            a = P("J4", pin); b = sh.end("J4", pin, 2.54); W(a, b); sh.power("+3V3_DIG", b[0], b[1], 90)
        else:
            sh.stub("J4", pin, net, 2.54)
    # booster (Good Display reference circuit, GDEY027T91 data sheet section 12)
    yr = 152.4                                   # +3V3_DIG -> L2 -> EPD_SW row
    sh.power("+3V3_DIG", 226.06, yr)
    sh.part("C12", 231.14, yr + 3.81); J(231.14, yr); sh.stub("C12", "2", "GND", 0)
    sh.part("L2", 240.03, yr, 90, ref_at=(240.03, yr - 2.54, 0, None), val_at=(240.03, yr + 2.54, 0, None))
    W((226.06, yr), P("L2", "1"))
    xsw = 251.46
    W(P("L2", "2"), (xsw, yr)); J(xsw, yr)
    sh.part("Q3", xsw - 2.54, yr + 15.24, 0, ref_at=(xsw + 1.27, yr + 13.97, 0, "left"),
            val_at=(xsw + 1.27, yr + 16.51, 0, "left"))
    W((xsw, yr), P("Q3", "3"))
    s3 = P("Q3", "2"); g3 = P("Q3", "1")
    ns = (s3[0], s3[1] + 2.54)
    W(s3, ns); J(*ns); W(ns, (ns[0] + 7.62, ns[1])); L("EPD_RESE", ns[0] + 7.62, ns[1], 0)
    sh.part("R24", ns[0], ns[1] + 3.81); sh.stub("R24", "2", "GND", 0)
    ng = (g3[0] - 3.81, g3[1])
    W(g3, (g3[0] - 10.16, g3[1])); J(*ng); L("EPD_GDR", g3[0] - 10.16, g3[1], 180)
    sh.part("R23", ng[0], ng[1] + 3.81, ref_at=(ng[0] - 1.905, ng[1] + 2.54, 0, "right"),
            val_at=(ng[0] - 1.905, ng[1] + 5.08, 0, "right"))
    sh.stub("R23", "2", "GND", 0)
    # PREVGH: D2 from EPD_SW, C13 to ground
    sh.part("D2", xsw + 7.62, yr, 180, ref_at=(xsw + 7.62, yr - 2.54, 0, None), val_at=(xsw + 7.62, yr + 2.54, 0, None))
    W((xsw, yr), P("D2", "2"))
    k2 = P("D2", "1")
    xg = k2[0] + 5.08
    W(k2, (xg + 7.62, yr)); J(xg, yr)
    sh.part("C13", xg, yr + 3.81); sh.stub("C13", "2", "GND", 0)
    L("PREVGH", xg + 7.62, yr, 0)
    # charge pump: C14 from EPD_SW, D3 clamp to ground, D4 to PREVGL
    yc = 139.7
    W((xsw, yr), (xsw, yc)); L("EPD_SW", xsw, (yr + yc) / 2, 180)
    sh.part("C14", xsw + 3.81, yc, 90, ref_at=(xsw + 3.81, yc - 2.54, 0, None), val_at=(xsw + 3.81, yc + 2.54, 0, None))
    W((xsw, yc), P("C14", "1"))
    ncp = (P("C14", "2")[0] + 7.62, yc)
    W(P("C14", "2"), ncp); J(*ncp)
    sh.part("D3", ncp[0], ncp[1] + 3.81, 90, ref_at=(ncp[0] + 1.905, ncp[1] + 2.54, 0, "right"),
            val_at=(ncp[0] + 1.905, ncp[1] + 5.08, 0, "right"))     # justify flips with the 90-degree symbol
    sh.stub("D3", "1", "GND", 0)
    sh.part("D4", ncp[0] + 7.62, yc, 0, ref_at=(ncp[0] + 7.62, yc - 5.08, 0, None), val_at=(ncp[0] + 7.62, yc - 2.54, 0, None))
    W(ncp, P("D4", "1"))
    a4 = P("D4", "2")
    xg2 = a4[0] + 5.08
    W(a4, (xg2 + 7.62, yc)); J(xg2, yc)
    sh.part("C20", xg2, yc + 3.81); sh.stub("C20", "2", "GND", 0)
    L("PREVGL", xg2 + 7.62, yc, 0)
    # panel capacitors, one per capacitor-only FPC pin (labels match the J4 lines)
    sh.text("Panel capacitors (at J4):", 223.52, 196.85)
    bank = (("C16", "+3V3_DIG"), ("C15", "EPD_VSH2"), ("C17", "EPD_VDD"), ("C18", "EPD_VSH1"),
            ("C19", "EPD_VSL"), ("C21", "EPD_VCOM"))
    for i, (ref, net) in enumerate(bank):
        x = 226.06 + i * 12.7
        sh.part(ref, x, 214.63)
        if net in RAIL_SYM:
            sh.stub(ref, "1", net, 0)
        else:
            b = sh.end(ref, "1", 2.54); W(P(ref, "1"), b); L(net, b[0], b[1], 0)
        sh.stub(ref, "2", "GND", 0)
    sh.text("BS1 low = 4-wire SPI. The booster switches only while the panel refreshes.", 223.52, 228.6)

    # ================================================================ H: ideal diode to the carrier (x 335..410, y 150..)
    sh.title("5 V OUTPUT: IDEAL DIODE", 338.455, 152.4)
    ux6, uy6 = 358.14, 172.72
    sh.part("U6", ux6, uy6, 0, ref_at=(ux6 + 2.54, uy6 - 8.89, 0, "left"), val_at=(ux6 + 2.54, uy6 + 8.89, 0, "left"))
    a = P("U6", "1"); W(a, (a[0] - 5.08, a[1])); L("BOOST_OUT", a[0] - 5.08, a[1], 180)
    a = P("U6", "3"); W(a, (a[0] - 5.08, a[1])); L("+5V_OUT", a[0] - 5.08, a[1], 180)        # CE = VOUT: reverse blocking
    sh.stub("U6", "4", "NC")
    sh.stub("U6", "2", "GND", 0)
    sh.stub("U6", "5", "NC")                                 # ST: open-drain status output, unused
    vo6 = P("U6", "6"); xc23 = vo6[0] + 5.08
    L("+5V_OUT", vo6[0] + 0.635, vo6[1], 0)
    sh.part("C23", xc23, vo6[1] + 3.81); J(xc23, vo6[1]); sh.stub("C23", "2", "GND", 0)
    xfb = vo6[0] + 20.32
    sh.part("FB1", xfb, vo6[1], 90, ref_at=(xfb, vo6[1] - 3.81, 0, None), val_at=(xfb, vo6[1] + 3.81, 0, None))
    W(vo6, P("FB1", "1"))
    xc26 = vo6[0] + 27.94
    W(P("FB1", "2"), (xc26 + 5.08, vo6[1]))
    sh.part("C26", xc26, vo6[1] + 3.81); J(xc26, vo6[1]); sh.stub("C26", "2", "GND", 0)
    sh.power("+5V_SW", xc26 + 5.08, vo6[1])
    sh.text("CE tied to VOUT: U6 turns off when the carrier side", 338.455, 190.5)
    sh.text("rises above BOOST_OUT, so a PC on carrier J1 cannot", 338.455, 194.31)
    sh.text("drive current back into U5 and on into the cell.", 338.455, 198.12)
    sh.text("FB1 / C26: filter on the 5 V to the carrier.", 338.455, 201.93)

    # ================================================================ test points (x 335..410, y 208..250)
    sh.title("TEST POINTS", 338.455, 210.82)
    sh.text("(bare pads, not in the BOM)", 360.68, 211.455)
    tps = [('TP1', 'VBUS'), ('TP2', 'VSYS'), ('TP3', 'VBAT'), ('TP4', 'BOOST_OUT'), ('TP5', '+5V_OUT'), ('TP6', 'BOOST_EN'), ('TP7', 'UV_SENSE'), ('TP8', 'TS'), ('TP9', 'CC_SUM'), ('TP10', 'EN1'), ('TP11', 'EN2'), ('TP12', 'GND'), ('TP13', 'GND'), ('TP14', 'VSYS'), ('TP15', 'GND')]
    for i, (ref, net) in enumerate(tps):
        x = 344.17 + (i // 5) * 25.4
        y = 217.17 + (i % 5) * 7.62
        sh.part(ref, x, y, 90, ref_at=(x - 3.302, y - 2.032, 0, None), val_at=(x - 3.302, y + 2.032, 0, None))
        b = (x + (5.08 if net == "GND" else 2.54), y)      # GND symbols clear of the value text
        W(P(ref, "1"), b)
        if net == "GND":
            sh.power("GND", *b)
        elif net in RAIL_SYM:
            sh.power(net, b[0], b[1], 270)
        else:
            L(net, b[0], b[1], 0)
    # ================================================================ power flags, notes
    for net, (x, y) in {"VBUS": (17.78, 116.84), "GND": (30.48, 116.84),
                        "BAT_N": (55.88, 116.84), "DW_VCC": (71.12, 116.84), "+5V_SW": (86.36, 116.84)}.items():
        sh.flag(x, y)
        W((x, y), (x, y + 2.54))
        if net in RAIL_SYM:
            sh.power(net, x, y + 2.54, 180 if net != "GND" else 0)
        else:
            L(net, x, y + 2.54, 0)
    sh.title("NOTES", 17.78, 210.82)
    notes = [
        "1. Stacks on the GLONASS carrier (Rev D): same 68 x 62 mm outline, M2.5 x 12 mm standoffs on the four corner holes, J2 onto carrier J6.",
        "2. Power: battery or USB -> U1 (power path, VSYS 3.0-4.4 V) -> U5 boost 4.85 V -> U6 ideal diode -> carrier +5V_SW. The carrier makes its own rails.",
        "3. Rev D carrier: 5 V on J6 pin 2 also reaches the carrier's +5V_VBUS_F (Q1 body diode) and its J1 VBUS pin (~4.4 V); a PC on J1 normally wins.",
        "4. The panel and its booster run from the carrier's +3V3_DIG, so nothing here can back-feed the carrier at power-up.",
        "5. All SMD parts sit on the bottom side (towards the carrier); the display is glued to the top side.",
    ]
    for i, s in enumerate(notes):
        sh.text(s, 17.78, 215.9 + i * 3.81)
    return sh


def write(sh):
    root = Q(ROOT)
    sch = ["kicad_sch", ["version", "20260306"], ["generator", Q("eeschema")], ["generator_version", Q("10.0")],
           ["uuid", root], ["paper", Q("A3")],
           ["title_block", ["title", Q("GLONASS carrier - battery + e-paper top board")], ["date", Q("2026-11-23")],
            ["rev", Q("A")], ["company", Q("jthystrup")],
            ["comment", "1", Q("1-cell LiPo, BQ24074 power path, TPS61023 5 V boost")],
            ["comment", "2", Q("2.7 in e-paper (GDEY027T91), onto carrier J6")]]]
    libsyms = ["lib_symbols"]
    for lid in sorted(sh.used):
        s = lib_symbol(lid)
        s[1] = Q(lid)
        libsyms.append(s)
    sch.append(libsyms)
    sch += sh.items
    sch.append(["sheet_instances", ["path", Q("/"), ["page", Q("1")]]])
    sch.append(["embedded_fonts", "no"])
    path = os.path.join(OUT, PROJ + ".kicad_sch")
    open(path, "w", encoding="utf-8", newline="\n").write(dump(sch) + "\n")
    print("schematic written:", os.path.abspath(path))


if __name__ == "__main__":
    write(build())
