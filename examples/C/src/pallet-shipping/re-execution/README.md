# Re-execution while preparing a pickup command

Open [PalletPickupReExecution.lf](PalletPickupReExecution.lf). The controller checks the pallet number and carton count and assigns the dock. The injected failure discards one segment's result and re-executes that segment from the last checkpoint. The forklift starts simulated pickup at most once.

Run from the parent directory.

~~~sh
python3 run.py model --case cached-last --case finish-last --case report-last
~~~

With a 4 ms exchange, the failure report at 31 ms leaves time to receive a fresh grant at 35 ms. The controller issues at 41 ms, the forklift starts one simulated pickup at the same logical time, and the manufacturer acknowledges delivery at 141 ms. Checking at completion produces a reply at 45 ms, past the 42 ms command deadline. The controller cannot use the initial grant at 41 ms because more than 35 ms have elapsed since evaluation. [Native LF diagram](program.svg) · [Logical execution sequences](execution.pdf)
