# A shipment placed on hold

Open [PalletPickupRevocation.lf](PalletPickupRevocation.lf). At 8 ms the model authority acknowledges the manufacturer's hold. A pickup command becomes available at 24 ms. A cached grant can satisfy its local age limit after revocation. A required fresh check denies pickup at 28 ms. The matched permission controls keep the shipment approved. Two input controls supply the wrong pallet or a load short one carton.

Run from the parent directory.

~~~sh
python3 run.py model --case revoked-cached --case revoked-recheck --case permitted-cached --case permitted-recheck --case wrong-pallet --case missing-carton
~~~

An on-time command issued after a hold violates the manufacturer's policy. The simulated forklift still delivers when the gate issues that command. The summary field `pickup_after_hold` records the violation. `dock_delivery` counts simulated delivery, including the held shipment. A fresh grant can precede a later hold. [Native LF diagram](program.svg) · [Logical execution sequences](execution.pdf)
