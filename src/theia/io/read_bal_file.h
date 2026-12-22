// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_IO_READ_BAL_FILE_H_
#define THEIA_IO_READ_BAL_FILE_H_

#include <string>

namespace theia {

class Reconstruction;

// Reads a Bundle Adjustment in the Large (BAL) dataset text file
// (https://grail.cs.washington.edu/projects/bal/) into a Theia Reconstruction.
//
// BAL uses the Bundler camera convention where cameras look down the -Z axis:
//   P = R * X + t
//   p = -P[0..1] / P[2]
//   p' = f * (1 + k1 * ||p||^2 + k2 * ||p||^4) * p
//
// Converting by the proper 180-degree X-rotation S = diag(1, -1, -1) maps BAL
// cameras exactly onto Theia's +Z PINHOLE camera model:
//   R_theia = S * R_bal
//   C_theia = -R_bal^T * t_bal
//   obs_theia = (obs_x, -obs_y)
// so reprojection residuals and squared errors match BAL to machine precision.
bool ReadBALFile(const std::string& bal_file, Reconstruction* reconstruction);

}  // namespace theia

#endif  // THEIA_IO_READ_BAL_FILE_H_
