# Checking permission on a timer

Open [PalletPickupTimer.lf](PalletPickupTimer.lf). A fault-free command becomes available at 30 ms. The conditional policy sends a request only if the command remains unavailable at that time. It observes equal-time completion before deciding. The fixed policy sends at 6 ms on every job.

Run from the parent directory.

~~~sh
python3 run.py model --case timer-healthy --case fixed-healthy --case timer-last12 --case timer-last13 --case fixed-last13
~~~

After a last-segment failure, a 12 ms exchange lets the conditional policy issue at the 42 ms deadline. A 13 ms exchange misses. The fixed check permits issue at 41 ms with a 13 ms exchange and costs one extra request on every healthy job. [Native LF diagram](program.svg) · [Logical execution sequences](execution.pdf)
