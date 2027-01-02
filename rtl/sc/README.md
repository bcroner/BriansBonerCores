`worker_*.sv` and `lane.sv` are copies of bcroner/BriansSupercompute at commit
`db4abecb45fb43d2f31e89f62c24e5f8831892ed` (`rtl/worker`, `rtl/lane`), unchanged: the
real 16-worker lane of that die. `sw/sc` has its getfactors worker program from the
same commit; only the link address in `link.ld` differs. Change them there, then
copy them here. The die around the lanes is `rtl/pkg/sc_die.sv`.
