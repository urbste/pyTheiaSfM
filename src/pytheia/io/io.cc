// Copyright (C) 2015 The Regents of the University of California (Regents).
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
// Author: Steffen Urban (urbse@googlemail.com), Shengyu Yin

#include "pytheia/io/io.h"


#include "theia/io/bundler_file_reader.h"
#include "theia/io/import_nvm_file.h"
#include "theia/io/io_wrapper.h"
#include "theia/io/populate_image_sizes.h"
#include "theia/io/read_1dsfm.h"
#include "theia/io/read_bal_file.h"
#include "theia/io/read_bundler_files.h"
#include "theia/io/read_strecha_dataset.h"
#include "theia/io/reconstruction_reader.h"
#include "theia/io/reconstruction_writer.h"
#include "theia/io/write_bundler_files.h"
#include "theia/io/write_colmap_files.h"
#include "theia/io/write_nerfstudio.h"
#include "theia/io/write_nvm_file.h"
#include "theia/io/write_ply_file.h"
#include "theia/io/write_sdfstudio.h"
#include "theia/io/write_transforms_json.h"

namespace pytheia {
namespace io {

void pytheia_io_classes(nb::module_& m) {
  nb::class_<theia::BundlerObservation>(m, "BundlerObservation")
      .def(nb::init<>())
      .def_rw("camera_index", &theia::BundlerObservation::camera_index)
      .def_rw("feature_index", &theia::BundlerObservation::feature_index)
      .def_rw("x", &theia::BundlerObservation::x)
      .def_rw("y", &theia::BundlerObservation::y);

  nb::class_<theia::BundlerPoint>(m, "BundlerPoint")
      .def(nb::init<>())
      .def_rw("position", &theia::BundlerPoint::position)
      .def_rw("color", &theia::BundlerPoint::color)
      .def_rw("view_list", &theia::BundlerPoint::view_list);

  nb::class_<theia::BundlerFileReader>(m, "BundlerFileReader")
      .def(nb::init<std::string, std::string>(), nb::arg("lists_filepath"),
           nb::arg("bundler_filepath"))
      .def("cameras", &theia::BundlerFileReader::cameras)
      .def("points", &theia::BundlerFileReader::points)
      .def("img_entries", &theia::BundlerFileReader::img_entries)
      .def("ParseBundleFile", &theia::BundlerFileReader::ParseBundleFile, ReleaseGil())
      .def("ParseListsFile", &theia::BundlerFileReader::ParseListsFile, ReleaseGil());

  nb::class_<theia::BundlerCamera>(m, "BundlerCamera")
      .def(nb::init<>())
      .def_rw("translation", &theia::BundlerCamera::translation)
      .def_rw("rotation", &theia::BundlerCamera::rotation)
      .def_rw("focal_length", &theia::BundlerCamera::focal_length)
      .def_rw("radial_coeff_1", &theia::BundlerCamera::radial_coeff_1)
      .def_rw("radial_coeff_2", &theia::BundlerCamera::radial_coeff_2);

  nb::class_<theia::ListImgEntry>(m, "ListImgEntry")
      .def(nb::init<>())
      .def_rw("filename", &theia::ListImgEntry::filename)
      .def_rw("second_entry", &theia::ListImgEntry::second_entry)
      .def_rw("focal_length", &theia::ListImgEntry::focal_length);

  m.def("ImportNVMFile", theia::ImportNVMFileWrapper,
        nb::arg("nvm_filepath"), ReleaseGil());
  m.def("PopulateImageSizesAndPrincipalPoints",
        theia::PopulateImageSizesAndPrincipalPointsWrapper,
        nb::arg("image_directory"), ReleaseGil());
  m.def("Read1DSFM", theia::Read1DSFMWrapper, nb::arg("dataset_directory"), ReleaseGil());
  m.def("ReadBALFile", theia::ReadBALFileWrapper, nb::arg("bal_file"), ReleaseGil());
  m.def("ReadBundlerFiles", theia::ReadBundlerFilesWrapper,
        nb::arg("lists_file"), nb::arg("bundle_file"), ReleaseGil());

  m.def("ReadStrechaDataset", theia::ReadStrechaDatasetWrapper,
        nb::arg("dataset_directory"), ReleaseGil());
  m.def("ReadReconstruction", theia::ReadReconstructionWrapper,
        nb::arg("input_file"), ReleaseGil());

  nb::class_<theia::ImportMessages>(m, "ImportMessages")
      .def(nb::init<>())
      .def_rw("error", &theia::ImportMessages::error)
      .def_prop_rw("file_not_found",
                   BoolGetter(&theia::ImportMessages::file_not_found),
                   BoolSetter(&theia::ImportMessages::file_not_found))
      .def_rw("warnings", &theia::ImportMessages::warnings);
  m.def("ReadColmapFiles", theia::ReadColmapFilesWrapper, nb::arg("path"),
        nb::arg("pixel_offset") = 0.0,
        "Read a COLMAP sparse model (cameras, images, points3D as .txt or "
        ".bin) from path or a folder below it. Returns (success, "
        "reconstruction, messages). pixel_offset is subtracted from the "
        "observations and the principal point (0.5 gives the OpenCV "
        "convention). See theia/io/read_colmap_files.h.", ReleaseGil());
  m.def("ReadOpenMVGSfMData", theia::ReadOpenMVGSfMDataWrapper,
        nb::arg("json_path"),
        "Read an OpenMVG sfm_data.json. Returns (success, reconstruction, "
        "messages). See theia/io/read_openmvg_sfm_data.h.", ReleaseGil());
  m.def(
      "WriteReconstruction",
      [](const theia::Reconstruction& reconstruction,
         const std::string& output_file, Bool write_full_reconstruction) {
        return theia::WriteReconstruction(reconstruction, output_file,
                                        write_full_reconstruction);
      },
      nb::arg("reconstruction"), nb::arg("output_file"),
      nb::arg("write_full_reconstruction") = false,
      "Write reconstruction to binary file. By default writes only estimated "
      "views and multi-view tracks (smaller file). Pass "
      "write_full_reconstruction=True to save the complete model.", ReleaseGil());
  m.def("WriteReconstructionJson", theia::WriteReconstructionJson,
        nb::arg("reconstruction"), nb::arg("output_json_file"), ReleaseGil());
  m.def("WriteBundlerFiles", theia::WriteBundlerFiles,
        nb::arg("reconstruction"), nb::arg("lists_file"),
        nb::arg("bundle_file"), ReleaseGil());
  m.def("WriteColmapFiles",
        [](const theia::Reconstruction& reconstruction,
           const std::string& output_directory,
           Bool binary) {
          return theia::WriteColmapFiles(
              reconstruction, output_directory, binary);
        },
        nb::arg("reconstruction"), nb::arg("output_directory"),
        nb::arg("binary") = false,
        "Write COLMAP files for the estimated views and tracks. With "
        "binary=False writes cameras.txt, images.txt, points3D.txt. With "
        "binary=True writes cameras.bin, images.bin, points3D.bin (COLMAP "
        "little-endian binary format).", ReleaseGil());
  m.def("WriteNVMFile", theia::WriteNVMFile, nb::arg("nvm_filepath"),
        nb::arg("reconstruction"), ReleaseGil());
  m.def("WritePlyFile", theia::WritePlyFile, nb::arg("ply_file"),
        nb::arg("reconstruction"), nb::arg("camera_color"),
        nb::arg("min_num_observations_per_point"), ReleaseGil());
  m.def(
      "WriteRigPlyFile",
      [](const std::string& ply_file,
         const theia::Reconstruction& reconstruction,
         const Eigen::Vector3i& sensor_color,
         int min_num_observations_per_point,
         const Eigen::Vector3i& capture_color,
         const Eigen::Vector3i& trajectory_color,
         const Eigen::Vector3i& baseline_color,
         int edge_samples) {
        return theia::WriteRigPlyFile(ply_file,
                                      reconstruction,
                                      sensor_color,
                                      min_num_observations_per_point,
                                      capture_color,
                                      trajectory_color,
                                      baseline_color,
                                      edge_samples);
      },
      nb::arg("ply_file"),
      nb::arg("reconstruction"),
      nb::arg("sensor_color"),
      nb::arg("min_num_observations_per_point") = 2,
      nb::arg("capture_color") = Eigen::Vector3i(255, 220, 0),
      nb::arg("trajectory_color") = Eigen::Vector3i(0, 220, 255),
      nb::arg("baseline_color") = Eigen::Vector3i(255, 0, 180),
      nb::arg("edge_samples") = 24,
      "Write a PLY with tracks, capture centers, sensor centers, and sampled "
      "polylines for the rig trajectory and intra-capture baselines.", ReleaseGil());
  m.def("WriteNerfStudio", theia::WriteNerfStudio,
        nb::arg("path_to_images"), nb::arg("reconstruction"),
        nb::arg("aabb_scale"), nb::arg("out_json_nerfstudio_file"), ReleaseGil());
  m.def("WriteTransformsJson", theia::WriteTransformsJson,
        nb::arg("path_to_images"), nb::arg("reconstruction"),
        nb::arg("out_json_file"),
        "Write transforms.json (instant-ngp / gsplat / Nerfstudio style) with "
        "camera-to-world matrices in OpenGL camera axes (y and z flipped "
        "relative to OpenCV). See theia/io/write_transforms_json.h.", ReleaseGil());
  m.def("WriteSdfStudio", theia::WriteSdfStudio,
        nb::arg("path_to_images"), nb::arg("reconstruction"),
        nb::arg("nearfar"), nb::arg("radius"), ReleaseGil());
}

void pytheia_io(nb::module_& m) {
  nb::module_ m_submodule = m.def_submodule("io");
  pytheia_io_classes(m_submodule);
}

}  // namespace io
}  // namespace pytheia
