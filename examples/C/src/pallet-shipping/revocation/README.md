# A shipment placed on hold

Open [PalletPickupRevocation.lf](PalletPickupRevocation.lf). At 8 ms the model authority acknowledges the manufacturer's hold. A pickup command becomes available at 24 ms. Only 24 ms have elapsed since the initial grant, so the cached decision still meets the 35 ms freshness requirement even though permission has been revoked. A required fresh check denies pickup at 28 ms. The matched permission controls keep the shipment approved. Two input controls supply the wrong pallet or a load short one carton.

Run from the parent directory.

~~~sh
python3 run.py model --case revoked-cached --case revoked-recheck --case permitted-cached --case permitted-recheck --case wrong-pallet --case missing-carton
~~~

An on-time command issued after a hold violates the manufacturer's policy. The simulated forklift still delivers when the `AccessControl` reactor issues that command. The summary field `pickup_after_hold` records the violation. `dock_delivery` counts simulated delivery, including the held shipment. A fresh grant can precede a later hold. [Native LF diagram](program.svg) · [Simulation traces](execution.pdf)

## Reading the hold traces

Compare `revoked-cached.csv` with `revoked-recheck.csv`. The manufacturer signals the hold to Auth. AccessControl receives no direct hold notification. In the cached case, the trace contains a `write` after `revocation_ack`. With a required check, Auth returns a denial and the trace ends without pickup. In `permitted-recheck.csv` the same check succeeds and the manufacturer acknowledges delivery.
