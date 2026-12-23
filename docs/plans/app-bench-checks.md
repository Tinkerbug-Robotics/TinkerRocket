# App bench checks

App fixes that merged without a check on a phone and a board. They came from #1211, the firmware bench-validation backlog, closed on 2026-12-02. The full procedure for each is in #1211 under the item number given. Run each the next time its setup (two rockets, a base station, a dead network, a fresh install) is at hand.

- [ ] **Fleet focus survives a bounce, and heals a dead pin** (#1040 #1052 #1042). #1211 item 63.
- [ ] **The predictor no longer freezes the link** (#1044 #1051 #1056). #1211 item 64.
- [ ] **Sim banner, Ground Test, and the flight delete** (#1061 #1084 #1080). #1211 item 65.
- [ ] **A failed OTA says why** (#1063). #1211 item 66.
- [ ] **Offline region matches what was fetched** (#1045). #1211 item 67.
- [ ] **Provisioning** (#1057). #1211 item 68.
- [ ] **Map** (#1068). #1211 item 69.
- [ ] **iOS background survival**. #1211 item 70.
- [ ] **Checkpoint B on the Galaxy A15 5G** (#624). #1211 item 71.
- [ ] **Shadow-phone field outing** (#624). #1211 item 72.

One that came later, with its own steps:

- [ ] **A pyro test never runs late**: refused by the rocket after a file download, and FIRE grey in the app during one. No live charge. [`pyro_test_never_late.txt`](../../tests/bench/pyro_test_never_late.txt).
