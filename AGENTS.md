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

## Structs and member variables

- Define types as `struct`s with all their members public, without
  `public:`, `private:` or `protected:` sections, as the factors
  (`lib/factors`), the calibration types (`lib/calib`) and the Ceres types
  (`lib/ceres`) are. Derive with `struct Bar : Foo`, a struct derives
  publicly.
- Name member variables without a trailing underscore, `sqrt_info` and not
  `sqrt_info_`. Read the member directly, for example `factor->num_residuals`,
  instead of adding a getter that only returns it.
- A member and a parameter or local with the same name hide one another:
  - in a constructor, initialize the member from the parameter in the
    initializer list, `covar{covar}`
  - in a setter, assign with `this->`, `this->sqrt_info = sqrt_info;`, a plain
    `sqrt_info = sqrt_info;` assigns the parameter to itself
  - in a member function, do not give a local the name of a member,
    `const Vec3 dr = dr + ...` reads the uninitialized local. Name it after
    what it is, for example `dr_c` for the corrected `dr`.
- Some modules still have classes with private members and underscore names,
  for example `Logger`, `Swf` and `SimRenderer`. Do not convert them as a side
  effect of another change. When you convert one, apply all of the above to
  the whole type.

## Class type aliases

Classes have an alias for their shared pointer inside the class, for example
`Factor::Ptr`, `ImuFactor::Ptr`, `CeresFactor::Ptr` and
`CalibTargetDetector::Ptr`, defined as the first public member of the class:

    struct Foo {
      using Ptr = std::shared_ptr<Foo>;
      ...
    };

- Before writing `std::shared_ptr<Foo>` check if `Foo` has an alias, for
  example with `grep -n "using Ptr" lib/.../Foo.hpp`, and use `Foo::Ptr`
  everywhere: in declarations, definitions, members, containers and return
  types. Do not write `std::shared_ptr<Foo>` when the alias exists.
- Double check that the alias is the right one. A derived class without its
  own alias inherits the one of its base, `Bar::Ptr` of a `Bar` derived from
  `Foo` without an alias is a `std::shared_ptr<Foo>`. Give the derived class
  its own alias before using `Bar::Ptr`. The alias needs the class
  definition, include the header that defines the class where it is used.
- If a class is used through a `std::shared_ptr` and has no alias, add
  `using Ptr = std::shared_ptr<Foo>;` as the first public member of the class.
  Do not add an alias outside the class, or with a different name, and do not
  add a second alias for a class that has one. A vector of shared pointers may
  have its alias next to it, `using Ptrs = std::vector<Ptr>;`, as in `Factor`.
- Use the alias in code you write or change. When you add an alias to a class,
  replace the spelled out `std::shared_ptr<Foo>` in the places that use it.
