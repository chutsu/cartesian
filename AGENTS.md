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
- Leave a blank line after the line that opens a namespace,
  `namespace cartesian {`, unless the next line opens a nested namespace,
  `namespace SE3 {`, then the blank line follows the last of them. Close a
  namespace with a comment, `} // namespace cartesian`.

## Errors

- Return a `Status`, or a `StatusOr<T>` with a value, for the errors at
  runtime: a missing file, a bad config or dataset, an unknown name. Do not
  throw. Create the error with `STATUS_ERROR(CODE, "message", ...)`, the
  `Status::Code` of its kind, e.g. `NOT_FOUND`, `IO_ERROR`, `PARSE_ERROR` or
  `INVALID_ARGUMENT`, see `lib/core/Status.hpp`, and pass it on with
  `RETURN_IF_ERROR` and `ASSIGN_OR_RETURN`.
- The kind is in the code, keep the message short, e.g. "Bad line %d in
  [%s]!" for a `PARSE_ERROR`. Check the code, not the message, when a caller
  handles an error.
- Use `FATAL` for the bugs, a broken precondition of the caller.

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

## Header docstrings

Every header starts with a docstring, right after `#pragma once` and before
the includes, with a summary, the contents and examples, as in the headers of
`lib/core`. A header with only one class has no such docstring, the docstring
of the class describes it and has the examples instead, see below.

    #pragma once

    /**
     * Statistics: random numbers, statistics of values and vectors, and
     * aligning trajectories.
     *
     * Contents:
     *
     * - Random numbers:
     *   - `randi`: Random integer
     *   - `randf`: Random number, uniform between two bounds
     *
     * - Statistics:
     *   - `mean`: Mean, also per coordinate of vectors
     *   - `rmse`: Root mean square, also per coordinate
     *
     * Examples:
     *
     *     mean(x);
     *     rmse(residuals);
     */

- The summary is one sentence, `<Header>: <what it holds>.`
- The contents list the free functions, the classes and the macros of the
  header, grouped, not the methods of the classes, they are documented where
  they are declared. A group is a `- <Group>:` line, followed by one
  `` - `name`: Description `` line per name, indented by two spaces. Separate
  the groups with a blank line. Name a function of a namespace with it,
  `SO3::exp`. Keep the descriptions short.
- The examples show how to use the header, indented by four spaces, with
  short comments. Check them against the code: the signatures, the return
  values and the conventions they claim must be right.
- Keep every line of the docstring within 80 columns, wrap a long description
  onto the next line, indented by four more spaces.
- Group the declarations with section comment blocks, one per group of the
  contents, with the name of the group in capitals, in the same order:

      /*****************************...
       * RANDOM NUMBERS
       *****************************.../

  The block has three lines and ends at column 80: a `/` followed by `*`s,
  ` * NAME`, and a space followed by `*`s and the closing `/`. The blocks are
  at the namespace level, around the functions and classes, not inside a
  class. Keep the declarations of a group together under its block, move a
  declaration and its docstring to its group if needed, but do not reorder
  the members of a class.
- Inside a class, group the members with section comments of `/`s instead,
  three lines that end at column 80, at the indentation of the members: a
  line of `/`s, `// NAME` padded with spaces to a closing `//`, and a line of
  `/`s:

      struct CalibProblem {
        ////////////////////////////////////////////...
        // CAMERA METHODS                           ...//
        ////////////////////////////////////////////...

  They are not part of the contents of the header.
- The `.cpp` file of a header has the same section blocks as the header, with
  the same names and in the same order: the `*` blocks of the groups of the
  contents around their definitions, and the `/` blocks of the methods of a
  class around the definitions of the methods, at the namespace level. A
  group without definitions in the `.cpp`, e.g. of macros, type aliases, data
  members or inline functions, has no block there. The `.cpp` of a header
  with only one class has no `*` blocks.
- When you add, remove or rename a free function, a class or a macro, update
  the contents, the section blocks and the examples that use it.

A header with only one class, and no free functions or macros, documents the
class instead: its docstring describes the class and ends with the examples,
indented by four spaces, without a contents list or section blocks:

    /**
     * A buffer of timestamped IMU measurements.
     *
     *     ImuBuffer buffer;
     *     buffer.add(ts, acc, gyr);
     *     const ImuBuffer window = buffer.extract(ts_i, ts_j);
     */
    struct ImuBuffer {

Every class has a docstring with a code example, also in a header with more
than one class: what the class is, and how to create and use it, indented by
four spaces like the examples of a header. A nested class is shown in the
example of the class it is in.

The header of a module that includes all its headers, e.g. `core.hpp`, lists
the headers in its contents, one `- Name.hpp: Description` line each, without
a group, and has no examples or section blocks:

    /**
     * All the timeline headers. Include the headers you use instead, this
     * header is for the code that uses most of them.
     *
     * Contents:
     *
     * - CameraEvent.hpp: Image of a camera
     * - ImuEvent.hpp: IMU measurement
     */

## Structs and member variables

- Define types as `struct`s with all their members public, without
  `public:`, `private:` or `protected:` sections, like all the types of the
  project. Derive with `struct Bar : Foo`, a struct derives publicly.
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
