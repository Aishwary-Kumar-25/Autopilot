# Predictive failsafe

A normal failsafe reacts once a limit has been crossed. When the battery voltage
is below the threshold or the GPS is gone, the safest remaining option is often
to land wherever the vehicle happens to be. That might be a field, a roof or a
lake. The predictive failsafe looks ahead instead. It asks two questions:

- **Is there still enough battery to get home?**
- **Will the GPS still be usable by the time the vehicle gets home?**

If the answer to either question is "only just", it turns home now, while it still
can. This was Arv's proposal from the ArduPilot-gaps list ("predictive failsafe").

Code: `control/predictive_failsafe.{hpp,cpp}` (vehicle-agnostic), wired through
`VehicleBase::run_predictor()` into the normal `control::Failsafe`. Tests:
`tests/test_predictive_failsafe.cpp` and three simulator scenarios.

## 1. Energy to get home (failsafe reason `energy`)

Each loop, the vehicle works out how long the navigator's RTL would take from
where it is now. That includes the climb to `RTL_ALT`, the cruise home at
`WP_SPEED`, braking and settling over home, and the descent (fast down to 5 m,
then `LAND_SPEED`). A vehicle that would not fly home just budgets for landing
where it is.

**With a pack capacity** (`BATT_CAPACITY`) and a current sensor:

```
needed = average current in flight (10 s filter) x time home
left   = BATT_CAPACITY x (1 - FS_PRED_RESERVE) - consumed mAh
needed x FS_PRED_MARGIN >= left   for 2 s   ->  return home now
```

At `needed x margin >= 60 % of left` it first sends the warning
"Battery: time to head home soon".

**Without a capacity** (or without a current sensor), it uses the voltage trend,
which needs `FS_BATT_LOW_V` to be set. It fits a least-squares line to 60 s of
1-second voltage averages. When the current is known, it fits voltage against
both time and current. That separates the slow discharge from the sag under load,
so a climb does not look like a dying pack. The fit also gives the pack's internal
resistance, which comes out as 0.012 ohm in the SITL. From the fit it predicts when
the voltage, under the return-flight load, reaches `FS_BATT_LOW_V`. If that comes
before the vehicle could be home (times the margin), it returns now.

Both methods run when both are available. The voltage trend also covers the case
where the capacity model is wrong, for example a pack that was not fully charged
at boot.

## 2. GPS getting worse (failsafe reason `gps_trend`)

Once the GPS is gone, no RTL is possible: the vehicle can only land where it is.
The receiver usually warns first, as the satellite count drops and HDOP rises.
This happens near buildings, in valleys, or as a jammer gets closer. The
predictor samples both values at 1 Hz over 20 s and fits a trend line. If all of
the following are true, it returns home while the position is still good:

- the fix is already marginal (10 or fewer satellites, or HDOP of 1.5 or more),
- the trend says it becomes unusable (fewer than 6 satellites or HDOP above 5)
  before the trip home is over, times the margin, plus 10 s,
- the vehicle is more than 10 m from home, still has a position, and would fly
  home (a multicopter with `FS_RTL = 1`).

A steady fix never triggers it, even a mediocre one such as 9 satellites at
HDOP 1.8. A receiver that does not report HDOP (99.99) is handled by the satellite
trend alone.

## Behaviour

- Both reasons are **latched and committed**, like the low-battery failsafe. A
  trend that "recovers" is not a reason to fly back out. Disarming clears them.
- The vehicle does what the normal failsafe does: `LAND` action, and a multicopter
  with a position and a home flies home first (RTL), then lands and disarms. If it
  loses its position on the way, it lands where it is.
- Ground station: STATUSTEXT messages "Battery only just enough to get home: RTL",
  "GPS getting worse: returning home while it can", and "Failsafe LAND: ENERGY" /
  "GPS_TREND". SYS_STATUS marks the battery unhealthy on an `energy` failsafe.
- On the ground (landed, or disarmed) nothing is learned or predicted.

## Parameters

| Name | Default | Meaning |
|---|---|---|
| `BATT_CAPACITY` | 0 mAh (SITL: 5000) | pack capacity; 0 = unknown, then only the voltage trend is used |
| `FS_PREDICT` | 3 | bitmask: 1 = energy to get home, 2 = GPS trend; 0 = off |
| `FS_PRED_RESERVE` | 15 % | land with at least this much of the pack left |
| `FS_PRED_MARGIN` | 1.2 | safety factor on the time and energy the trip home needs |
| `FS_BATT_LOW_V` | 0 V | (existing) reactive low-voltage threshold; the voltage trend predicts reaching it |

The predictor belongs to `VehicleManager`, so its settings carry over when the
vehicle type is switched at runtime. The power module feeds it through
`VehicleManager::set_battery({voltage, current, consumed_mah})`. If only the
current is measured, the manager integrates mAh itself.

## Results in the simulator

Each new scenario was also run with `FS_PREDICT 0` (the reactive failsafes only)
to show what the prediction changes:

| Scenario | With prediction | Without (`FS_PREDICT 0`) |
|---|---|---|
| `quad_energy_rtl`: 3.8 of 5 Ah used, waypoint 400 m out | turns home 185 m out, lands at home with 16 % left | flies all the way to the 400 m waypoint; with `FS_BATT_LOW_V` 14 V the low-voltage failsafe turns it around there, and it is down to 12 % and still 60 m from home when the run ends |
| `quad_battery_trend`: no capacity, `FS_BATT_LOW_V` 14 V | predicts 14 V about 80 s ahead and turns home 250 m out; the reactive failsafe never fires | flies the whole 400 m leg; the reactive failsafe fires at 14 V, 80 m from home, and it is still in the air when the run ends |
| `quad_gps_fade`: GPS fades while it loiters 150 m out | turns home about 12 s into the fade and lands at home with a fix the whole time | the fix is lost 150 m out and it lands there |

Randomized: 30 runs of each new scenario (wind, pack state, fade timing) all pass,
and all 21 scenarios x 10 randomized runs (210 runs) pass with no false trigger in
the old scenarios.

## Limits and next steps

- **Wind** is not modelled separately. The return current is the measured
  in-flight average, and the return speed is `WP_SPEED`. A strong headwind on the
  way back that the vehicle can't hold `WP_SPEED` against would make the trip
  slower than predicted. `FS_PRED_MARGIN` covers moderate cases. A wind estimate
  from the rotor-drag model could be added.
- `BATT_CAPACITY` assumes the pack was full at boot, as ArduPilot does. The
  voltage trend backs this up if `FS_BATT_LOW_V` is set.
- A linear voltage fit is optimistic just before a LiPo's knee. The 60 s window
  and the margin keep it safe in the SITL, but it needs checking on a real pack.
- The GPS trend uses satellites and HDOP only. Receiver jamming indicators (for
  example u-blox `jamInd`, AGC) would make it earlier and sharper.
- Rovers, boats and ROVs use the energy prediction (they stop), but not the GPS
  trend, because their failsafe does not drive home yet.
- Not done yet: a preflight check that the uploaded mission fits in the battery.
