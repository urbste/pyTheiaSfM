#pragma once

#include <string>
#include <tuple>

#include "theia/io/imported_reconstruction.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/view_graph/view_graph.h"

namespace theia {

std::tuple<bool, Reconstruction> ImportNVMFileWrapper(
    const std::string& nvm_filepath);
std::tuple<bool, Reconstruction> PopulateImageSizesAndPrincipalPointsWrapper(
    const std::string& image_directory);
std::tuple<bool, Reconstruction, ViewGraph> Read1DSFMWrapper(
    const std::string& dataset_directory);
std::tuple<bool, Reconstruction> ReadBALFileWrapper(
    const std::string& bal_file);
std::tuple<bool, Reconstruction> ReadBundlerFilesWrapper(
    const std::string& lists_file, const std::string& bundle_file);
std::tuple<bool, Reconstruction> ReadStrechaDatasetWrapper(
    const std::string& dataset_directory);
std::tuple<bool, Reconstruction> ReadReconstructionWrapper(
    const std::string& input_file);
std::tuple<bool, Reconstruction, ImportMessages> ReadColmapFilesWrapper(
    const std::string& path, const double pixel_offset);
std::tuple<bool, Reconstruction, ImportMessages> ReadOpenMVGSfMDataWrapper(
    const std::string& json_path);

}  // namespace theia
