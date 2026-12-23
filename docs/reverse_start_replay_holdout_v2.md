# Frozen holdout: the reverse-start check on UrbanNav Hong Kong

Pushed before the check runs on the windows below. It tests
`--heading-latch-direction-check` as of `d540e2a`
([reverse starts](imu_fusion.md#reverse-starts)), which was developed on the
starts of the [first replay](reverse_start_replay_holdout.md). Decided once; the
result is recorded whatever it is.

## Data

UrbanNav Hong Kong Deep-Urban-1, Harsh-Urban-1 and Medium-Urban-1 (NovAtel
rover, Xsens IMU, 1 Hz GNSS). Downloaded again and converted with
`scripts/convert_urbannav_hk_to_ppc_layout.py`; all 15 converted files have the
SHA256 recorded in [contract v2](online_pva_default_switch_holdout_v2.md) and
the [KF hold holdout](navi776_kf_hold_holdout.md).

- **Never used for this check.** Its predecessors ran on these runs, but only at
  the first heading latch of each. The option-off filter gives that latch at TOW
  455354, 184510 and 95791. Only the third is in a window; that window is left
  out.
- **What was looked at:** the starts in the truth (19, 27 and 9), those three
  latch times, and the left-out window, run to test the script.

## Method

As in the first replay: `scripts/analysis/replay_starts.py` cuts out every start
and runs it as recorded and mirrored.

- **Binary:** built from `d540e2a`, SHA256
  `bbe9a85366ce19541a32c1b27819ead4b5c641b8030d6725c9812c31b47ef8c5`.
- **Lever arm:** zero, the declared assumption for UrbanNav.
- **Command:** `replay_starts.py --only unseen --min-windows 30`.

## Rule

The limits of the first replay, unchanged:

- **Wrong turns:** at most 0.5 % of the plain windows that latch moving forward.
  With at most 54 windows, that means none.
- **Right turns:** at least 90 % of the mirrored windows that latch moving forward.
- **Pass:** both, with at least 30 latched windows of each kind (200 before; there
  are not that many here). Fewer is undecided, anything else fails.

Real reverse starts, windows whose vehicle moves below 0.1 m/s at the latch, and
windows that never latch are reported one by one; the first two count as the
script counts them. A pass supports recommending the option for road vehicles. It
does not show a wrong-turn rate below 0.5 %: no wrong turn in 54 still allows
about 5 %.
