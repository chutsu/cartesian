# Agent guidelines

## Code style

- Keep every line within 80 columns, the `ColumnLimit` of `.clang-format`.
  Run `clang-format -i` on the files you change.
- Prevent line wraps. Do not let a statement wrap over several lines because
  it is too long, restructure it so that it fits on one line:
  - use short local names or aliases for long types and values, for example
    `const auto pose = ParamBlock::POSE;` and `std::vector<double *> ptrs{...}`
  - use the class type aliases, see below
  - split a long expression into named intermediate values
- Function signatures with many parameters may wrap, one parameter per line.
  Keep the parameter names short and meaningful instead of renaming them for
  the sake of the width.

## Headers

- Keep the `#include` lines sorted. Group them in blocks separated by a blank
  line, and sort each block alphabetically:
  1. the matching header of a `.cpp` file, first
  2. standard library headers, `<...>`
  3. third party headers, `<...>`
  4. headers of this project, `"..."`, first the ones of the parent
     directories, `"../..."`, then the ones of the same directory and below,
     as separate blocks

  Sort by path, ignoring the case. Within the block of the same directory and
  below, list the includes of subdirectories first and then the files of the
  directory itself, like a file explorer lists them (directories first).
- When you add an `#include`, put it in its place in the sorted block, do not
  append it to the end. Do not reorder includes of files that you are not
  changing otherwise.
- `.clang-format` has `SortIncludes: false`, so `clang-format` does not do this
  for you.

## Class type aliases

Classes have aliases for their shared pointers, for example `FactorPtr`,
`ImuFactorPtr`, `CeresFactorPtr` and `CalibTargetDetectorPtr`, defined as
`using FooPtr = std::shared_ptr<Foo>;`.

- Before writing `std::shared_ptr<Foo>` check if `Foo` has an alias, for
  example with `grep -rn "using FooPtr" lib`, and use it everywhere: in
  declarations, definitions, members, containers and return types. Do not
  write `std::shared_ptr<Foo>` when the alias exists.
- Double check that the alias is the right one, `Foo` and `FooPtr` must name
  the same class, and that it is visible where it is used, include the header
  that defines it.
- If a class is used through a `std::shared_ptr` and has no alias, add it with
  the class, as a forward declaration followed by the alias, above the class:

      class Foo;
      using FooPtr = std::shared_ptr<Foo>;

  and name it `FooPtr`. Do not invent a different name or a second alias for a
  class that has one.
- Use the alias in code you write or change. When you add an alias to a class,
  replace the spelled out `std::shared_ptr<Foo>` in the places that use it.
