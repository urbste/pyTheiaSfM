// Copyright (C) 2014 The Regents of the University of California (Regents).
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above
//       copyright notice, this list of conditions and the following
//       disclaimer in the documentation and/or other materials provided
//       with the distribution.
//
//     * Neither the name of The Regents or University of California nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// Please contact the author of this library if you have any questions.
// Author: Chris Sweeney (cmsweeney@cs.ucsb.edu)

#include "theia/io/reconstruction_reader.h"

#include <Eigen/Core>
#include <cereal/archives/portable_binary.hpp>
#include <glog/logging.h>

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>   // NOLINT
#include <iostream>  // NOLINT
#include <string>
#include <utility>
#include <vector>

#include "theia/sfm/reconstruction.h"

namespace theia {
namespace {

// Returns false and leaves the reconstruction empty if the content does not have
// the expected layout.
bool ReadArchive(std::istream* input_reader,
                 const bool without_orientation_prior,
                 Reconstruction* reconstruction,
                 std::string* error) {
  internal::reading_views_without_orientation_prior = without_orientation_prior;
  bool success = true;
  try {
    // Make sure that Cereal is able to finish executing before returning.
    cereal::PortableBinaryInputArchive input_archive(*input_reader);
    input_archive(*reconstruction);
  } catch (const std::exception& e) {
    *error = e.what();
    *reconstruction = Reconstruction();
    success = false;
  }
  internal::reading_views_without_orientation_prior = false;
  return success;
}

}  // namespace

bool ReadReconstruction(const std::string& input_file,
                        Reconstruction* reconstruction) {
  CHECK_NOTNULL(reconstruction);
  CHECK_EQ(reconstruction->NumViews(), 0) << "You must provide an empty "
                                             "reconstruction before reading a "
                                             "reconstruction from disk";
  CHECK_EQ(reconstruction->NumTracks(), 0) << "You must provide an empty "
                                              "reconstruction before reading a "
                                              "reconstruction from disk";

  std::ifstream input_reader(input_file, std::ios::in | std::ios::binary);
  if (!input_reader.is_open()) {
    LOG(ERROR) << "Could not open the file: " << input_file << " for reading.";
    return false;
  }

  std::string error;
  if (ReadArchive(&input_reader, false, reconstruction, &error)) {
    return true;
  }
  // Files from before August 2025 have no orientation priors, which the version
  // number does not tell.
  input_reader.clear();
  input_reader.seekg(0);
  std::string unused_error;
  if (ReadArchive(&input_reader, true, reconstruction, &unused_error)) {
    return true;
  }
  LOG(ERROR) << "Could not read a reconstruction from " << input_file << ": "
             << error;
  return false;
}

}  // namespace theia
