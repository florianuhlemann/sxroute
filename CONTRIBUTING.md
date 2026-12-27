# Contributing

Bug reports and pull requests are welcome.

**Reports.** The most useful thing is the router input: `<out>.in.json` from the adapter, with the seed and
`sxroute --version`. It holds part references, net names and positions of your board. If that is confidential, cut the
case down to a few nets, or describe it with a small board like those in `router/tests/run_tests.py`.

**Changes.** Before a pull request:

```bash
cd router && cargo fmt --check && cargo clippy --locked -- -D warnings && cargo test --locked && cargo build --release --locked && cd ..
python3 router/tests/run_tests.py
python3 kicad/tests/test_python.py
```

With KiCad installed also, with KiCad's own Python (see the README):

```bash
$KP router/tests/test_adapter.py /tmp/sxroute-adapter
$KP router/tests/test_pours.py /tmp/sxroute-pours
```

A new feature or a fix comes with a test that fails without it. The same input must give the same board, whatever the
number of threads.

**Licence.** What you contribute is under the MIT licence of the project. Send only what you may license that way: no code
from GPL projects (KiCad, Freerouting), and no boards that belong to somebody else.
