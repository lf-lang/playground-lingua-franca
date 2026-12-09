# Pallet pickup and delivery to shipping

A beverage manufacturer's palletizing robot reports that a pallet is ready. A logistics contractor's controller prepares the pickup command and checks the manufacturer's permission. The simulated autonomous forklift reports arrival at the assigned shipping dock, and the manufacturer records the acknowledgement. The input for order 17 is pallet 204, twelve cartons, dock 3. The manufacturer can place the shipment on hold while the command is being prepared. All three C-target LF programs share this application.

| Program | Evidence available to the contractor | Compare |
| --- | --- | --- |
| [PalletPickupReExecution](re-execution/README.md) | A failed software segment reports a fault before it is re-executed. | Check on that report, at completion, or use the cached decision. |
| [PalletPickupTimer](timer/README.md) | The controller knows when a fault-free command should be ready. | Check if unfinished at that time or check early on every job. |
| [PalletPickupRevocation](revocation/README.md) | The manufacturer can withdraw permission while the command is being prepared. | Compare a cached decision with a required new check. Match both against runs where permission remains granted. |

Run from this directory with LF CLI 0.13.0, CMake and a C compiler. Python 3.10 or newer drives the checks. A logical run also works without SST installed.

~~~sh
python3 run.py model
python3 run.py model --case permitted-recheck --order-id 29 --pallet 517 --cartons 18 --dock 7
~~~

Every output directory contains a manifest, a summary, and per-job event traces. A fresh directory is created by default. The manifest identifies the clock and hashes the LF sources. The runner checks the order, pallet, carton count and dock carried by the pickup and delivery. It verifies exactly one simulated pickup per issued command and zero pickups and deliveries for each withheld command. Simulated travel takes 100 model units. The software deadline applies at command issue.

For a live run, use a prepared `podc-2027-experiments` checkout with its Auth101 fixture, Java 17, Node.js and Python with `cryptography`. A trusted loopback adapter connects to a real Java Auth server, its Node.js management client and a Python SST entity. A verdict represents the contractor's eligibility to obtain a session key for the service `ResourceA`. The adapter maps that service-level verdict to one active order. The application checks the pallet and load locally. Eligibility is evaluated again only when the selected policy requests a new decision.

~~~sh
python3 run.py live --experiments /path/to/podc-2027-experiments --scale 5 --case revoked-cached --case revoked-recheck --case permitted-recheck
~~~

The three example directories contain native LF SVGs and trace-derived PDF execution sequences. The experiments checkout contains the shared sequence from command issue through dock acknowledgement, the source review and reproduction notes.
