// Copyright 2025 Fictionlab sp. z o.o.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "ros_aruco_opencv/board_loader.hpp"

#include <cstddef>
#include <numeric>
#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

namespace ros_aruco_opencv {
    namespace {
        bool parse_board(const YAML::Node& desc, BoardDescription& out, std::string& err) {
            try {
                out.name = desc["name"].as<std::string>();
                out.frame_at_center = desc["frame_at_center"].as<bool>();
                out.markers_x = desc["markers_x"].as<int>();
                out.markers_y = desc["markers_y"].as<int>();
                out.marker_size = desc["marker_size"].as<double>();
                out.separation = desc["separation"].as<double>();
                out.first_id = desc["first_id"].as<int>();
                return true;
            } catch (const YAML::Exception& e) {
                err = e.what();
                return false;
            }
        }

        cv::Ptr<cv::aruco::Board> make_grid_board(const BoardDescription& description, const cv::Ptr<cv::aruco::Dictionary>& dict) {
            #if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
            auto ids = std::vector<int>(static_cast<std::size_t>(description.markers_x * description.markers_y));
            std::ranges::iota(ids, description.first_id);
            cv::Ptr<cv::aruco::Board> board = cv::makePtr<cv::aruco::GridBoard>(
                cv::Size(description.markers_x, description.markers_y), description.marker_size, description.separation, *dict, ids
            );
            #else
            cv::Ptr<cv::aruco::Board> board = cv::aruco::GridBoard::create(
                description.markers_x, description.markers_y, description.marker_size, description.separation, dict, description.first_id
            );
            #endif
            if (!description.frame_at_center) {
                return board;
            }
            const double offset_x = (description.markers_x * (description.marker_size + description.separation) - description.separation) / 2.0;
            const double offset_y = (description.markers_y * (description.marker_size + description.separation) - description.separation) / 2.0;
            #if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
            auto obj_points = std::vector(board->getObjPoints());
            #else
            auto obj_points = std::vector(board->objPoints);
            #endif
            for (auto& obj : obj_points) {
                for (auto& point : obj) {
                    point.x -= offset_x;
                    point.y -= offset_y;
                }
            }
            #if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
            return cv::makePtr<cv::aruco::Board>(obj_points, *dict, board->getIds());
            #else
            return cv::aruco::Board::create(obj_points, dict, board->ids);
            #endif
        }
    }

    bool BoardLoader::loadFromFile(
        const std::string& path,
        const cv::Ptr<cv::aruco::Dictionary>& dictionary,
        std::vector<std::pair<std::string, cv::Ptr<cv::aruco::Board>>>& out_boards,
        std::string& error_message
    ) {
        out_boards.clear();
        YAML::Node descriptions;
        try {
            descriptions = YAML::LoadFile(path);
        } catch (const YAML::Exception& e) {
            error_message = fmt::format("Failed to load board descriptions: {}", e.what());
            return false;
        }

        if (!descriptions.IsSequence()) {
            error_message = "Failed to load board descriptions: root node is not a sequence";
            return false;
        }

        for (const YAML::Node& desc : descriptions) {
            BoardDescription board_description;
            if (std::string perr; !parse_board(desc, board_description, perr)) {
                error_message = fmt::format("Failed to parse board: {}", perr);
                return false;
            }
            const auto board = make_grid_board(board_description, dictionary);
            out_boards.emplace_back(board_description.name, board);
        }
        return true;
    }
}
