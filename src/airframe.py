"""IEA Quad X model for local ArduCopter SITL. All dimensions use SI units."""

import json
import math

IEA_MASS_KG = 1.000  # selected simulation mass, including the battery
IEA_DIAGONAL_M = 0.400  # provisional distance between opposite motor centres
IEA_PROP_IN = 10
IEA_BATTERY_MAH = 4000
IEA_CELLS = 4
IEA_MOTORS = 4

# SunnySky X2216 III 880 KV, 14.8 V, APC 1047 static bench data.
# https://en.rcsunnysky.com/x-fixedwingseries/44.html
# Only interpolate near hover. 1650 gf is a brief bench reference.
_IEA_BENCH = ((100, 0.6), (200, 1.3), (300, 2.3), (400, 3.4), (500, 4.7))
_IEA_BENCH_MAX_GF = 1650.0


def iea_model(mass=IEA_MASS_KG, diagonal=IEA_DIAGONAL_M):
    diameter = IEA_PROP_IN * 0.0254
    if not math.isfinite(diagonal) or diagonal / math.sqrt(2) <= diameter:
        raise ValueError("Quad X propeller discs overlap or touch")
    thrust_gf = mass * 1000 / IEA_MOTORS
    for (lo, a), (hi, b) in zip(_IEA_BENCH, _IEA_BENCH[1:]):
        if lo <= thrust_gf <= hi:
            amps = a + (thrust_gf - lo) * (b - a) / (hi - lo)
            break
    else:
        raise ValueError("Outside the 100–500 gf per motor hover reference range")
    reference_v = 14.8
    maximum_v = round(4.2 * IEA_CELLS, 2)
    # SIM_Motor scales static thrust with squared voltage. This is an
    # effective thrust fraction at full charge, not a PWM or PID setting.
    fraction = thrust_gf / _IEA_BENCH_MAX_GF * (reference_v / maximum_v) ** 2
    return {
        "mass": mass, "diagonal_size": diagonal, "num_motors": IEA_MOTORS,
        "disc_area": round(IEA_MOTORS * math.pi * (diameter / 2) ** 2, 8),
        "refVoltage": reference_v, "refCurrent": round(IEA_MOTORS * amps, 5),
        "refAlt": 20, "maxVoltage": maximum_v,
        "battCapacityAh": IEA_BATTERY_MAH / 1000, "hoverThrOut": round(fraction, 7),
    }


IEA_MODEL = iea_model()
IEA_DEFAULTS = {
    "FRAME_CLASS": 1, "FRAME_TYPE": 1, "BATT_CAPACITY": IEA_BATTERY_MAH,
    "SIM_BATT_VOLTAGE": IEA_MODEL["maxVoltage"],
    "SIM_BATT_CAP_AH": IEA_MODEL["battCapacityAh"],
}
IEA_EXPECTED = {
    **IEA_DEFAULTS,
    "SIM_FRM_MASS": IEA_MODEL["mass"],
    "SIM_FRM_DIAG_SZ": IEA_MODEL["diagonal_size"],
    "SIM_FRM_DISCAREA": IEA_MODEL["disc_area"],
    "SIM_FRM_REF_VOLT": IEA_MODEL["refVoltage"],
    "SIM_FRM_REF_AMP": IEA_MODEL["refCurrent"],
    "SIM_FRM_REF_ALT": IEA_MODEL["refAlt"],
    "SIM_FRM_BAT_VOLT": IEA_MODEL["maxVoltage"],
    "SIM_FRM_BAT_CAP": IEA_MODEL["battCapacityAh"],
    "SIM_FRM_HOVR_THR": IEA_MODEL["hoverThrOut"],
}


def iea_files():
    return {
        "iea-x.json": json.dumps(IEA_MODEL, indent=2, allow_nan=False) + "\n",
        "iea.parm": "".join(f"{key} {value}\n" for key, value in IEA_DEFAULTS.items()),
    }
