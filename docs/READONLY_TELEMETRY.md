# Read-only calibration telemetry (D1 v1)

For the physical PA9/U13-to-ESP connection and power considerations, see
[ESP_BRIDGE_WIRING.md](ESP_BRIDGE_WIRING.md).

T2 remains the existing 93-value record, normally at 100 Hz. It includes the four
learned parameters (charge gain/offset, discharge gain/offset), four applied DAC
coefficients, observation counts, PI state and persistence flags. USART1 always
emits telemetry at 921600 baud, 8-N-1. USB mirrors it after `telemetry on`, which
the dashboard normally sends on USB Connect.

D1 adds identity and learning evidence approximately once per second on both
outputs. No request, extra task or 50 kHz control change is needed. D1 and T2
share one nonblocking UART DMA submission: a second immediate DMA call would
otherwise drop D1 while T2 is transmitting. Each record ends independently with
CRLF. Maximum buffers are 640 + 288 bytes. Busy DMA drops the complete pair.

## D1 wire order

`D1` followed by exactly 21 comma-separated values and CRLF:

| Position | Name | Encoding / meaning |
| --- | --- | --- |
| 1 | controller_ms | Unsigned 32-bit uptime, wraps. |
| 2 | build_tag | Eight hex digits; same image tag as `diag runtime`. |
| 3 | uid | 24 hex digits, UID words 0/1/2 in that order. |
| 4 | reset_flags | Eight hex digits; captured reset flags. |
| 5–6 | accepted, rejected | Accepted includes restored checkpoint evidence; rejected counts since learner initialization and is not checkpointed. |
| 7–8 | windows_p, windows_n | Direction-specific evidence counts. |
| 9–10 | mean_p_uA, spread_p_uA | Charge weighted nominal-current mean and standard deviation, microamps. |
| 11–12 | mean_n_uA, spread_n_uA | Discharge equivalents; mean is signed. |
| 13 | gain_threshold_uA | Configured gain excitation threshold, microamps. |
| 14 | gain_eligible | Bit 0 charge / bit 1 discharge: accumulated moments/count permit gain fitting on a subsequent otherwise qualifying observation. |
| 15 | last_rejection | 0 accepted, 1 unknown input, 2 energy rail, 3 insufficient on-time, 4 uncertainty, 5 fitting failure. Last completed core attempt, not every current gate. Zero counts mean no completed attempt. |
| 16 | sigma_mJ | Last evaluated uncertainty, millijoules; may belong to an uncertainty-rejected attempt. |
| 17 | residual_mJ | Last successful fit's pre-update energy residual, millijoules. |
| 18 | weight_ppm | Last attempt's weight times 1e6; divide by 1e6 for J^-2. Zero after rejection. |
| 19 | window_ms | Configured minimum learning window. |
| 20 | min_on_us | Configured minimum direction on-time, microseconds. |
| 21 | max_sigma_uA | Maximum equivalent-current uncertainty, microamps. |

Non-hex fields are decimal integers. Scaled signed fields use INT32_MIN
(-2147483648) as an invalid/nonfinite sentinel and saturate finite overflow to
the remaining int32 range. Encoding uses no float printf or heap. Identity is
provenance, not authentication. The candidate manifest also gives the full ELF
GNU build ID and image SHA-256 behind the short build tag.

Restored accepted counts do not imply a new observation this boot. Reason 0 with
zero weight means no accepted attempt is reported since learner initialization;
do not display it as a newly accepted window. Last residual/uncertainty are not
checkpointed either.

For direction d with weighted moments (Q, S, R): mean = S/Q and
spread = sqrt(max(0, R/Q - mean^2)). No evidence reports zero mean/spread and no
eligibility. Gain eligibility currently requires five previous direction-specific
windows and variance >= gain_excitation^2 (default spread threshold 0.6 A).
It does not bypass freshness, on-time, rail, uncertainty or applied-output gates.
D1 is a summary, not the individual 600 ms observations or a replayable fit log.

## Read-only access

The updated ESP wraps D1 like T2:

`W1,<boot_id>,<capture_us>,<prepared_us>,<drops>,D1,<21 values>`

The D1-aware dashboard accepts USB, raw UDP and timestamped TCP. Board calibration
shows the parameters plus spread and eligibility. D1 is excluded from graph/sample
Hz and retained in raw ingress. The ESP's own USB console prints bridge identity;
it is not a continuous mirror of STM32 telemetry. Bridge `/status` describes the
bridge separately from the STM32 stream.

Calibration reset/import/checkpoint requests, control commands, detailed runtime
CLI diagnostics and crash-journal retrieval remain USB-only. There is no wireless
RPC or command forwarding. Autonomous learning and qualified saves need no PC.

## Settling and resource limits

Use T2 to track parameters against informative accepted updates, and D1 to check
whether gains had enough excitation to move. Flat values during idle, physical
limits, stale feedback or insufficient spread are not evidence of convergence.
Eligible stable parameters indicate stability on observed data, not guaranteed
accuracy at untested currents. No automatic "calibration complete" flag is added.
A future Setup assessment also needs coverage, bounds, residual/uncertainty and
a separate validation run.

The 72-byte evidence snapshot is reused by the telemetry producer. Only its copy
runs with interrupts masked; arithmetic/encoding run unlocked at low priority.
Core/checkpoint ABI and persistence format are unchanged. Buffers and processing
are bounded. Physical measurement of the new binary's stack/timing remains
necessary; a build and host tests alone do not certify hardware behavior.
