# Contributing

## Problems and ideas

Use the [issue forms](https://github.com/ALENOC/volpe-studio/issues/new/choose). One
problem per issue. Reports from other Fox units are especially useful, also when
everything works.

## Code

- Build and test in `volpe/`: `cargo test --workspace`, then
  `RUSTFLAGS=-Dwarnings cargo build --workspace --all-targets`.
- Keep dependencies few and the code synchronous. Interface texts go through `s.t`, `tr`
  or `say`; a test fails when a language lacks one.
- Source files are ASCII. The translated READMEs and license summaries in `docs/` are UTF-8.
- Submit only work you wrote or may license: contributions are accepted under the
  GPL-3.0-or-later. Do not send code, data or text taken from other scanner software.

## Translations

Each language is a table in `volpe/crates/volpe-gui/src/lang/`, keyed by the English
text. Letters outside ASCII are written as `\u{...}`. If that is a nuisance, list the
corrections in an issue as "shown text -> better text".

The READMEs are `README.md` (English) and `docs/README.<language>.md`: a change to one
should reach the others. The license summaries are in `docs/license/`; the only valid
license text is the English one in `LICENSE`.
