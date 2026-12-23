"""IEA Quad X model for local ArduCopter SITL. All dimensions use SI units."""

import json
import math

IEA_MASS_KG = 1.000  # selected simulation mass, including the battery
IEA_DIAGONAL_M = 0.400  # provisional distance between opposite motor centres
IEA_PROP_IN = 10
IEA_BATTERY_MAH = 4000
IEA_CELLS = 4
IEA_MOTORS = 4

# ArduCopter MOT_PWM_TYPE enum. This is a SITL startup default only.
# https://ardupilot.org/copter/docs/parameters.html#mot-pwm-type-output-pwm-type
IEA_DSHOT_TYPE = 6
_MOTOR_PROTOCOLS = {
    0: "PWM", 1: "OneShot", 2: "OneShot125", 3: "Brushed",
    4: "DShot150", 5: "DShot300", 6: "DShot600", 7: "DShot1200",
    8: "PWMRange", 9: "PWMAngle",
}


def motor_protocol_name(value):
    if value is None or not math.isfinite(value):
        return "—"
    return _MOTOR_PROTOCOLS.get(value, f"#{value:g}")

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
IEA_BASELINE = {
    "FRAME_CLASS": 1, "FRAME_TYPE": 1, "MOT_PWM_TYPE": IEA_DSHOT_TYPE,
    "BATT_CAPACITY": IEA_BATTERY_MAH,
    "SIM_BATT_VOLTAGE": IEA_MODEL["maxVoltage"],
    "SIM_BATT_CAP_AH": IEA_MODEL["battCapacityAh"],
}
# Only for the 1 kg IEA simulation, in ArduCopter 4.7+ units. The hover
# estimate follows this model's static thrust scale, not a PWM fraction.
_IEA_HOVER = math.floor(IEA_MODEL["hoverThrOut"] * 1000) / 1000
# Two halvings of the default rate gains. With the ring inertia model,
# angular acceleration per unit thrust input scales as 1/(diameter*hover).
IEA_TUNE = {
    "MOT_THST_HOVER": _IEA_HOVER,
    "MOT_BAT_VOLT_MIN": round(3.3 * IEA_CELLS, 2),
    "MOT_BAT_VOLT_MAX": IEA_MODEL["maxVoltage"],
    "PSC_D_ACC_P": round(0.1 * _IEA_HOVER, 5),
    "PSC_D_ACC_I": round(0.2 * _IEA_HOVER, 5),
    **{f"ATC_RAT_{axis}_{term}": gain / 4
       for axis in ("RLL", "PIT")
       for term, gain in (("P", 0.135), ("I", 0.135), ("D", 0.0036))},
}
IEA_DEFAULTS = {**IEA_BASELINE, **IEA_TUNE}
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


def iea_matches(name, value):
    # ArduCopter can learn the hover estimate in flight and save it on landing.
    return math.isclose(value, IEA_EXPECTED[name], rel_tol=1e-5,
                        abs_tol=0.015 if name == "MOT_THST_HOVER" else 0.0)


def iea_files(*, baseline=False):
    params = IEA_BASELINE if baseline else IEA_DEFAULTS
    return {
        "iea-x.json": json.dumps(IEA_MODEL, indent=2, allow_nan=False) + "\n",
        "iea.parm": "".join(f"{key} {value}\n" for key, value in params.items()),
    }
