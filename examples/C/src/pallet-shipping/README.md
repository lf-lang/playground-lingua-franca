# Pallet pickup and delivery to shipping

A beverage manufacturer's palletizing robot reports that a pallet is ready. A logistics contractor's controller prepares the pickup command and checks the manufacturer's permission. The simulated autonomous forklift reports arrival at the assigned shipping dock, and the manufacturer records the acknowledgement. The input for order 17 is pallet 204, twelve cartons, dock 3. The manufacturer can place the shipment on hold while the command is being prepared. All three C-target LF programs share this application.

| Program | Evidence available to the contractor | Compare |
| --- | --- | --- |
| [PalletPickupReExecution](re-execution/README.md) | A failed software segment reports a fault before it is re-executed. | Check on that report, at completion, or use the cached decision. |
| [PalletPickupTimer](timer/README.md) | The controller knows when a fault-free command should be ready. | Check if unfinished at that time or check early on every job. |
| [PalletPickupRevocation](revocation/README.md) | The manufacturer can withdraw permission while the command is being prepared. | Compare a cached decision with a required new check. Match both against runs where permission remains granted. |

Copy this directory anywhere on a POSIX host with LF CLI 0.13.0, CMake, a C compiler and Python 3.10 or newer. Run the following commands from the copy.

~~~sh
python3 run.py model
python3 run.py model --case permitted-recheck --order-id 29 --pallet 517 --cartons 18 --dock 7 --out runs/alternate-order
~~~

Each shipping run contains a manifest, a summary, and per-job event traces. A fresh directory is created by default. The manifest identifies the clock and hashes the LF sources. The runner checks the order, pallet, carton count and dock carried by the pickup and delivery. It verifies exactly one simulated pickup per issued command and zero pickups and deliveries for each withheld command. The simulated trip takes 100 ms in LF logical time. The software deadline applies at command issue.

The controller also requires a recent authorization decision. At most 35 ms may elapse between the authority's evaluation and command issue. In these simulations, the `Auth` reactor evaluates each request when it is sent. The trace field `age_ns` records the elapsed time from that evaluation to issue in nanoseconds. A hold can take effect during this interval.

The `AccessControl` reactor checks the load, permission, freshness and deadline before issuing the pickup command. The forklift reports delivery directly to the palletizing robot and `AccessControl`. The delivery reaction in `AccessControl` has no output. This lets both receivers process arrival at the same LF tag without a delay on the feedback connection. If the command becomes available at the scheduled check time, `CheckOnTimer` processes the command first and skips the request.

## What to inspect

The example runs entirely in this directory. The traces record LF logical time, the intended time of each event. By default, LF waits until the system clock reaches that time before processing the event. Actual processing may be later. The runner sets the adapter port to zero for every model job. No authority process, network connection, separate checkout or Python packages are needed. The checked-in SVG and PDF files show the reactor diagrams and event sequences for each program.

A full run writes to `runs/shipping-suite`. Repeating it creates `shipping-suite-2`, then `shipping-suite-3`. Pass `--out` to choose another unused directory. In `summary.csv`, compare `outcome`, `extra_requests`, `pickup_after_hold` and `dock_delivery`. Open a case CSV to see the order of events and their logical times in nanoseconds.
