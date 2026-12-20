# Agent guidelines

## Code style

- Keep every line within 80 columns, the `ColumnLimit` of `.clang-format`.
  Run `clang-format -i` on the files you change.
- Prevent line wraps. Do not let a statement wrap over several lines because
  it is too long, restructure it so that it fits on one line:
  - use short local names or aliases for long types and values, for example
    `const auto pose = ParamBlock::POSE;` and `std::vector<double *> ptrs{...}`
  - use the `...Ptr` aliases, for example `ImuFactorPtr`, instead of
    `std::shared_ptr<ImuFactor>`
  - split a long expression into named intermediate values
- Function signatures with many parameters may wrap, one parameter per line.
  Keep the parameter names short and meaningful instead of renaming them for
  the sake of the width.
