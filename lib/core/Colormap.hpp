#pragma once

/**
 * Colormap: RGB colors in [0, 255] of a value `t` in [0, 1], the values
 * outside are clamped.
 *
 * Contents:
 *
 * - Colormaps:
 *   - `colormap::jet`: Blue, cyan, yellow, red
 *   - `colormap::gray`: Black to white
 *   - `colormap::hot`: Black, red, yellow, white
 *   - `colormap::cool`: Cyan to magenta
 *   - `colormap::turbo`: Improved rainbow
 *   - `colormap::viridis`: Perceptually uniform, blue to yellow
 *   - `colormap::inferno`: Perceptually uniform, black to yellow
 *   - `colormap::plasma`: Perceptually uniform, blue to yellow
 *
 * Examples:
 *
 *     const Vec3i rgb = colormap::viridis(0.5);
 *     colormap::gray(1.0);             // {255, 255, 255}
 *     colormap::jet(error / max_error);
 */
#include "DataType.hpp"

namespace cartesian {
namespace colormap {

/*******************************************************************************
 * COLORMAPS
 ******************************************************************************/

/**
 * MATLAB-style jet colormap.
 *
 * Transitions: dark blue -> blue -> cyan -> green -> yellow -> red -> dark red
 *
 * @param t Scalar in [0, 1].
 * @return  RGB triplet with each channel in [0, 255].
 */
Vec3i jet(const double t);

/**
 * Grayscale colormap.
 *
 * Transitions: black -> white
 *
 * @param t Scalar in [0, 1].
 * @return  RGB triplet with each channel in [0, 255].
 */
Vec3i gray(const double t);

/**
 * Hot colormap, simulating blackbody radiation.
 *
 * Transitions: black -> red -> yellow -> white
 *
 * @param t Scalar in [0, 1].
 * @return  RGB triplet with each channel in [0, 255].
 */
Vec3i hot(const double t);

/**
 * Cool colormap.
 *
 * Transitions: cyan -> magenta
 *
 * @param t Scalar in [0, 1].
 * @return  RGB triplet with each channel in [0, 255].
 */
Vec3i cool(const double t);

/**
 * Turbo colormap, Google's perceptually improved jet replacement.
 *
 * Transitions: dark purple -> blue -> cyan -> green -> yellow ->
 * orange -> red -> dark red
 *
 * Reference:
 *   https://ai.googleblog.com/2019/08/turbo-improved-rainbow-colormap-for.html
 *
 * @param t Scalar in [0, 1].
 * @return  RGB triplet with each channel in [0, 255].
 */
Vec3i turbo(const double t);

/**
 * Viridis colormap, the default perceptually uniform colormap from
 * matplotlib.
 *
 * Transitions: dark purple -> blue -> teal -> green -> yellow
 *
 * Reference: https://bids.github.io/colormap/
 *
 * @param t Scalar in [0, 1].
 * @return  RGB triplet with each channel in [0, 255].
 */
Vec3i viridis(const double t);

/**
 * Inferno colormap, a perceptually uniform colormap from matplotlib.
 *
 * Transitions: black -> dark purple -> red -> orange -> pale yellow
 *
 * Reference: https://bids.github.io/colormap/
 *
 * @param t Scalar in [0, 1].
 * @return  RGB triplet with each channel in [0, 255].
 */
Vec3i inferno(const double t);

/**
 * Plasma colormap, a perceptually uniform colormap from matplotlib.
 *
 * Transitions: dark purple -> purple -> red -> orange -> pale yellow
 *
 * Reference: https://bids.github.io/colormap/
 *
 * @param t Scalar in [0, 1].
 * @return  RGB triplet with each channel in [0, 255].
 */
Vec3i plasma(const double t);

} // namespace colormap
} // namespace cartesian
