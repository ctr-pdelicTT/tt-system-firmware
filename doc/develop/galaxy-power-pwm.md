# Galaxy AICLK and NOP power control

The Galaxy PI consumes the existing 0x2B BMC sample in watts per ASIC.
Before the first complete sample it adds no restriction. From the configured
Fmax down to Fmin, its virtual frequency sets an AICLK ceiling. Below Fmin
the ceiling remains at Fmin and the frequency deficit maps linearly to NOP duty.

| Kconfig option | Default |
| --- | ---: |
| `CONFIG_TT_GALAXY_POWER_KP` | 3200 kHz/W |
| `CONFIG_TT_GALAXY_POWER_KI` | 1600 kHz/(W·s) |
| `CONFIG_TT_GALAXY_POWER_LEAK_MS` | 10000 ms |
| `CONFIG_TT_GALAXY_POWER_TIMEOUT_MS` | 5000 ms |
| `CONFIG_TT_GALAXY_POWER_NOP_RANGE_MHZ` | 200 MHz |
| `CONFIG_TT_GALAXY_POWER_NOP_PWM_PERIOD_MS` | 20 ms |
| `CONFIG_TT_GALAXY_POWER_FAILSAFE_NOP_DUTY` | 60% |
| `CONFIG_TT_GALAXY_POWER_RELEASE_RATE_MHZ_PER_SEC` | 100 virtual MHz/s |

The nominal 1 ms DVFS worker derives PWM phase from ARC uptime. It applies
partial duty changes at the next eligible period and evaluates the current
phase after delays. It rounds normal duty to the nearest whole ON millisecond
with ties upward. Zero and full requests take effect on the next eligible
DVFS pass. No missed edges are replayed. ARC clocks have independent uptime
origins. This build has no per-ASIC phase assignment.

A valid packet arriving after the communication timeout seeds the PI at the
fail-safe command before applying the new proportional term. While packets
are stale, no integration takes place and the ceiling is Fmin. Fail-safe
uses the greater of the configured nonzero duty and the last Galaxy demand,
rounded up to a whole slot. Fail-safe does not guarantee a particular PSU
power level. Recovery permits immediate tightening and limits relaxation
while the PI and the command converge. Calibrate fail-safe duty, range and
release rate on hardware before relying on them.

Original protection ON takes effect immediately. While it requests NOP,
Galaxy OFF cannot change the effective state. A falling effective request
during a DVFS pass is evaluated with that pass's Galaxy phase before an
AICLK increase. The PI blocks its positive integral correction and leakage
when the original actuator imposes a stronger restriction. Its Galaxy
command also holds against proportional relaxation under that override
and ramps upward when the override is released. A protection release can
still reduce effective duty by relinquishing the original protection
request. The policy does not delay the protection decision.

The normal Galaxy ceiling and its priority over a conflicting host minimum
are retained. The Galaxy ceiling still applies in forced AICLK and sweep
modes, with Galaxy PWM suspended. During reset-safe operation the original
250 MHz cap takes precedence. Galaxy PWM also suspends in ASIC A3, when Tensix is gated
or when NoC access is being reconfigured. In these modes, or when the PLL cannot
reach Fmin, the PSU target may be unreachable. The original TDP and Doppler
NOP conditions still see the final target from the previous DVFS pass. A
Galaxy ceiling can therefore activate those conditions or prevent their
original release thresholds from being reached when the feature is enabled.

An ARC broadcast sends the original even/odd counter. Supported Blackhole
LLK kernels use the parity to select a MOP. PLL success and a broadcast are
software observations. Measure LLK response, the shortest reliable pulse,
VCORE transients and aggregate PSU ripple on the target workload.

## Read-only telemetry

The legacy tags and counter semantics are unchanged. The following tags
are appended only when Galaxy control is enabled. Use `tt telem <tag> x`
when an SMC shell is enabled or read `data_pointer + 4 * tag` via the
existing ARC telemetry interface.

| Tag | Value |
| ---: | --- |
| 81 | PI output as signed kHz before the recovery limit |
| 82 | Galaxy virtual command as signed kHz after the recovery limit or during fail-safe |
| 83 | Galaxy AICLK ceiling in bits 15:0, original target in bits 31:16, both in MHz. Galaxy ceiling is zero before the first packet. |
| 84 | Requested duty in basis points in bits 15:0, latched Galaxy ON time in ms in bits 23:16, period in ms in bits 31:24 |
| 85 | Status bits below |

| Bit in tag 85 | State |
| ---: | --- |
| 0 | Has received a valid packet |
| 1 | Communication fail-safe |
| 2 | Galaxy relaxation limited during recovery or original override |
| 3 | Original frequency restriction stronger than the Galaxy ceiling |
| 4 | Original NOP protection request |
| 5 | Galaxy PWM phase request |
| 6 | Effective ARC NOP state |
| 7 | Galaxy PWM available in the current mode |
| 8 | Special mode or Tensix unavailable |
| 9 | Host minimum higher than the Galaxy ceiling |
| 10 | Final target and last successful programmed frequency both at Fmin |

The telemetry window need not resolve each PWM edge. Use the existing
`kernel_throttle` trace and NOP duration/count tags for additional observation.
