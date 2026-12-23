/*
 * Copyright (c) 2023, Czech Technical University in Prague
 * Copyright (c) 2019, paplhjak
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *    * Redistributions of source code must retain the above copyright
 *      notice, this list of conditions and the following disclaimer.
 *
 *    * Redistributions in binary form must reproduce the above copyright
 *      notice, this list of conditions and the following disclaimer in the
 *      documentation and/or other materials provided with the distribution.
 *
 *    * Neither the name of the copyright holder nor the names of its
 *      contributors may be used to endorse or promote products derived from
 *      this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <draco_point_cloud_transport/conversion_utilities.h>
#include <draco/compression/expert_encode.h>
#include <draco/compression/encode.h>
#include <draco/point_cloud/point_cloud_builder.h>

#include <format>
#include <cstdint>
#include <cstring>
#include <exception>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <point_cloud_interfaces/point_cloud2_layout.hpp>
#include <point_cloud_interfaces/msg/compressed_point_cloud2.hpp>
#include <rcpputils/tl_expected/expected.hpp>

#include <draco_point_cloud_transport/cloud.hpp>
#include <draco_point_cloud_transport/draco_publisher.hpp>

namespace draco_point_cloud_transport
{

using enum draco::GeometryAttribute::Type;
using sensor_msgs::msg::PointField;

// Field names that carry packed RGB(A) color and therefore need the color tweak.
static const std::unordered_set<std::string> kColorFieldNames{"rgb", "rgba"};

static std::unordered_map<std::string, draco::GeometryAttribute::Type> attributeTypes = {
  {"x", POSITION},
  {"y", POSITION},
  {"z", POSITION},
  {"pos", POSITION},
  {"position", POSITION},
  {"vp_x", POSITION},
  {"vp_y", POSITION},
  {"vp_z", POSITION},
  {"rgb", COLOR},
  {"rgba", COLOR},
  {"r", COLOR},
  {"g", COLOR},
  {"b", COLOR},
  {"a", COLOR},
  {"nx", NORMAL},
  {"ny", NORMAL},
  {"nz", NORMAL},
  {"normal_x", NORMAL},
  {"normal_y", NORMAL},
  {"normal_z", NORMAL},
};

void DracoPublisher::declareParameters(const std::string & base_topic)
{
  rcl_interfaces::msg::ParameterDescriptor encode_speed_paramDescriptor;
  encode_speed_paramDescriptor.name = "encode_speed";
  encode_speed_paramDescriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  encode_speed_paramDescriptor.description =
    "0 = slowest speed, but the best compression 10 = fastest, but the worst compression.";
  encode_speed_paramDescriptor.set__integer_range(
    {rcl_interfaces::msg::IntegerRange()
      .set__from_value(0)
      .set__to_value(10)
      .set__step(1)});
  declareParam<int>(
    encode_speed_paramDescriptor.name, config_.encode_speed,
    encode_speed_paramDescriptor);
  getParam<int>(encode_speed_paramDescriptor.name, config_.encode_speed);

  rcl_interfaces::msg::ParameterDescriptor decode_speed_paramDescriptor;
  decode_speed_paramDescriptor.name = "decode_speed";
  decode_speed_paramDescriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  decode_speed_paramDescriptor.description =
    "0 = slowest speed, but the best compression 10 = fastest, but the worst compression.";
  decode_speed_paramDescriptor.set__integer_range(
    {rcl_interfaces::msg::IntegerRange()
      .set__from_value(0)
      .set__to_value(10)
      .set__step(1)});
  declareParam<int>(
    decode_speed_paramDescriptor.name, config_.decode_speed,
    decode_speed_paramDescriptor);
  getParam<int>(decode_speed_paramDescriptor.name, config_.decode_speed);

  rcl_interfaces::msg::ParameterDescriptor encode_method_paramDescriptor;
  encode_method_paramDescriptor.name = "encode_method";
  encode_method_paramDescriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  encode_method_paramDescriptor.description =
    "Encoding process method, 0 = auto, 1 = KD-tree, 2 = sequential";
  encode_method_paramDescriptor.set__integer_range(
    {rcl_interfaces::msg::IntegerRange()
      .set__from_value(0)
      .set__to_value(2)
      .set__step(1)});
  declareParam<int>(
    encode_method_paramDescriptor.name, config_.encode_method,
    encode_method_paramDescriptor);
  getParam<int>(encode_method_paramDescriptor.name, config_.encode_method);

  rcl_interfaces::msg::ParameterDescriptor deduplicate_paramDescriptor;
  deduplicate_paramDescriptor.name = "deduplicate";
  deduplicate_paramDescriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
  deduplicate_paramDescriptor.description =
    "Remove duplicate point entries.";
  declareParam<bool>(deduplicate_paramDescriptor.name, true, deduplicate_paramDescriptor);
  getParam<bool>(deduplicate_paramDescriptor.name, config_.deduplicate);

  rcl_interfaces::msg::ParameterDescriptor force_quantization_paramDescriptor;
  force_quantization_paramDescriptor.name = "force_quantization";
  force_quantization_paramDescriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
  force_quantization_paramDescriptor.description =
    "Force attribute quantization. Attributes of type float32 must be quantized for kd-tree "
    "encoding.";
  declareParam<bool>(
    force_quantization_paramDescriptor.name, config_.force_quantization,
    force_quantization_paramDescriptor);
  getParam<bool>(force_quantization_paramDescriptor.name, config_.force_quantization);

  rcl_interfaces::msg::ParameterDescriptor quantization_POSITION_paramDescriptor;
  quantization_POSITION_paramDescriptor.name = "quantization_POSITION";
  quantization_POSITION_paramDescriptor.type =
    rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  quantization_POSITION_paramDescriptor.description =
    "Number of bits for quantization of POSITION type attributes.";
  quantization_POSITION_paramDescriptor.set__integer_range(
    {rcl_interfaces::msg::IntegerRange()
      .set__from_value(0)
      .set__to_value(31)
      .set__step(1)});
  declareParam<int>(
    quantization_POSITION_paramDescriptor.name, config_.quantization_POSITION,
    quantization_POSITION_paramDescriptor);
  getParam<int>(quantization_POSITION_paramDescriptor.name, config_.quantization_POSITION);

  rcl_interfaces::msg::ParameterDescriptor quantization_NORMAL_paramDescriptor;
  quantization_NORMAL_paramDescriptor.name = "quantization_NORMAL";
  quantization_NORMAL_paramDescriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  quantization_NORMAL_paramDescriptor.description =
    "Number of bits for quantization of NORMAL type attributes.";
  quantization_NORMAL_paramDescriptor.set__integer_range(
    {rcl_interfaces::msg::IntegerRange()
      .set__from_value(0)
      .set__to_value(31)
      .set__step(1)});
  declareParam<int>(
    quantization_NORMAL_paramDescriptor.name, config_.quantization_NORMAL,
    quantization_NORMAL_paramDescriptor);
  getParam<int>(quantization_NORMAL_paramDescriptor.name, config_.quantization_NORMAL);

  rcl_interfaces::msg::ParameterDescriptor quantization_COLOR_paramDescriptor;
  quantization_COLOR_paramDescriptor.name = "quantization_COLOR";
  quantization_COLOR_paramDescriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  quantization_COLOR_paramDescriptor.description =
    "Number of bits for quantization of COLOR type attributes.";
  quantization_COLOR_paramDescriptor.set__integer_range(
    {rcl_interfaces::msg::IntegerRange()
      .set__from_value(0)
      .set__to_value(31)
      .set__step(1)});
  declareParam<int>(
    quantization_COLOR_paramDescriptor.name, config_.quantization_COLOR,
    quantization_COLOR_paramDescriptor);
  getParam<int>(quantization_COLOR_paramDescriptor.name, config_.quantization_COLOR);

  rcl_interfaces::msg::ParameterDescriptor quantization_TEX_COORD_paramDescriptor;
  quantization_TEX_COORD_paramDescriptor.name = "quantization_TEX_COORD";
  quantization_TEX_COORD_paramDescriptor.type =
    rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  quantization_TEX_COORD_paramDescriptor.description =
    "Number of bits for quantization of TEX_COORD type attributes.";
  quantization_TEX_COORD_paramDescriptor.set__integer_range(
    {rcl_interfaces::msg::IntegerRange()
      .set__from_value(0)
      .set__to_value(31)
      .set__step(1)});
  declareParam<int>(
    quantization_TEX_COORD_paramDescriptor.name, config_.quantization_TEX_COORD,
    quantization_TEX_COORD_paramDescriptor);
  getParam<int>(quantization_TEX_COORD_paramDescriptor.name, config_.quantization_TEX_COORD);

  rcl_interfaces::msg::ParameterDescriptor quantization_GENERIC_paramDescriptor;
  quantization_GENERIC_paramDescriptor.name = "quantization_GENERIC";
  quantization_GENERIC_paramDescriptor.type =
    rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  quantization_GENERIC_paramDescriptor.description =
    "Number of bits for quantization of GENERIC type attributes.";
  quantization_GENERIC_paramDescriptor.set__integer_range(
    {rcl_interfaces::msg::IntegerRange()
      .set__from_value(0)
      .set__to_value(31)
      .set__step(1)});
  declareParam<int>(
    quantization_GENERIC_paramDescriptor.name, config_.quantization_GENERIC,
    quantization_GENERIC_paramDescriptor);
  getParam<int>(quantization_GENERIC_paramDescriptor.name, config_.quantization_GENERIC);

  rcl_interfaces::msg::ParameterDescriptor expert_quantization_paramDescriptor;
  expert_quantization_paramDescriptor.name = "expert_quantization";
  expert_quantization_paramDescriptor.type =
    rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  expert_quantization_paramDescriptor.description =
    "WARNING: Apply user specified quantization for PointField entries. User must specify all "
    "entries at parameter server.";
  declareParam<bool>(
    expert_quantization_paramDescriptor.name, config_.expert_quantization,
    expert_quantization_paramDescriptor);
  getParam<bool>(expert_quantization_paramDescriptor.name, config_.expert_quantization);

  rcl_interfaces::msg::ParameterDescriptor expert_attribute_types_paramDescriptor;
  expert_attribute_types_paramDescriptor.name = "expert_attribute_types";
  expert_attribute_types_paramDescriptor.type =
    rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  expert_attribute_types_paramDescriptor.description =
    "WARNING: Apply user specified attribute types for PointField entries. User must specify all "
    "entries at parameter server.";
  declareParam<bool>(
    expert_attribute_types_paramDescriptor.name, config_.expert_attribute_types,
    expert_attribute_types_paramDescriptor);
  getParam<bool>(expert_attribute_types_paramDescriptor.name, config_.expert_attribute_types);

  // we call get param at runtime to get the latest value for these
  declareParam<std::string>("attribute_mapping.attribute_type.x", "POSITION");
  declareParam<std::string>("attribute_mapping.attribute_type.y", "POSITION");
  declareParam<std::string>("attribute_mapping.attribute_type.z", "POSITION");
  declareParam<int>("attribute_mapping.quantization_bits.x", 16);
  declareParam<int>("attribute_mapping.quantization_bits.y", 16);
  declareParam<int>("attribute_mapping.quantization_bits.z", 16);
  declareParam<int>("attribute_mapping.quantization_bits.rgb", 16);
  declareParam<bool>("attribute_mapping.rgba_tweak.rgb", true);
  declareParam<bool>("attribute_mapping.rgba_tweak.rgba", false);

  auto param_change_callback =
    [this](const std::vector<rclcpp::Parameter> & parameters) -> rcl_interfaces::msg::
    SetParametersResult
    {
      auto result = rcl_interfaces::msg::SetParametersResult();
      result.successful = true;
      for (auto parameter : parameters) {
        if (parameter.get_name().ends_with("expert_quantization")) {
          config_.expert_quantization = parameter.as_bool();
          return result;
        } else if (parameter.get_name().ends_with("force_quantization")) {
          config_.force_quantization = parameter.as_bool();
          return result;
        } else if (parameter.get_name().ends_with("encode_speed")) {
          config_.encode_speed = static_cast<int>(parameter.as_int());
          if (!(config_.encode_speed >= 0 && config_.encode_speed <= 10)) {
            RCLCPP_ERROR_STREAM(
              getLogger(), "encode_speed value range should be between [0, 10] ");
          }
          return result;
        } else if (parameter.get_name().ends_with("decode_speed")) {
          config_.decode_speed = static_cast<int>(parameter.as_int());
          if (!(config_.decode_speed >= 0 && config_.decode_speed <= 10)) {
            RCLCPP_ERROR_STREAM(
              getLogger(), "decode_speed value range should be between [0, 10] ");
          }
          return result;
        } else if (parameter.get_name().ends_with("encode_method")) {
          config_.encode_method = static_cast<int>(parameter.as_int());
          return result;
        } else if (parameter.get_name().ends_with("deduplicate")) {
          config_.deduplicate = parameter.as_bool();
          return result;
        } else if (parameter.get_name().ends_with("quantization_POSITION")) {
          config_.quantization_POSITION = static_cast<int>(parameter.as_int());
          if (!(config_.quantization_POSITION >= 1 && config_.quantization_POSITION <= 31)) {
            RCLCPP_ERROR_STREAM(
              getLogger(), "quantization_POSITION value range should be between [1, 31] ");
          }
          return result;
        } else if (parameter.get_name().ends_with("quantization_NORMAL")) {
          config_.quantization_NORMAL = static_cast<int>(parameter.as_int());
          if (!(config_.quantization_NORMAL >= 1 && config_.quantization_NORMAL <= 31)) {
            RCLCPP_ERROR_STREAM(
              getLogger(), "quantization_NORMAL value range should be between [1, 31] ");
          }
          return result;
        } else if (parameter.get_name().ends_with("quantization_COLOR")) {
          config_.quantization_COLOR = static_cast<int>(parameter.as_int());
          if (!(config_.quantization_COLOR >= 1 && config_.quantization_COLOR <= 31)) {
            RCLCPP_ERROR_STREAM(
              getLogger(), "quantization_COLOR value range should be between [1, 31] ");
          }
          return result;
        } else if (parameter.get_name().ends_with("quantization_TEX_COORD")) {
          config_.quantization_TEX_COORD = static_cast<int>(parameter.as_int());
          if (!(config_.quantization_TEX_COORD >= 1 && config_.quantization_TEX_COORD <= 31)) {
            RCLCPP_ERROR_STREAM(
              getLogger(), "quantization_TEX_COORD value range should be between [1, 31] ");
          }
          return result;
        } else if (parameter.get_name().ends_with("quantization_GENERIC")) {
          config_.quantization_GENERIC = static_cast<int>(parameter.as_int());
          if (!(config_.quantization_GENERIC >= 1 && config_.quantization_GENERIC <= 31)) {
            RCLCPP_ERROR_STREAM(
              getLogger(), "quantization_GENERIC value range should be between [1, 31] ");
          }
          return result;
        } else if (parameter.get_name().ends_with("expert_attribute_types")) {
          config_.expert_attribute_types = parameter.as_bool();
          return result;
        }
      }
      return result;
    };
  setParamCallback(param_change_callback);
}

tl::expected<std::unique_ptr<draco::PointCloud>, std::string> DracoPublisher::convertPC2toDraco(
  const sensor_msgs::msg::PointCloud2 & PC2, const std::string & topic, bool deduplicate,
  bool expert_encoding) const
{
  const auto maybe_layout = point_cloud_interfaces::validatePointCloud2(PC2);
  if (!maybe_layout) {
    return tl::make_unexpected(maybe_layout.error());
  }
  return convertPC2toDraco(PC2, topic, deduplicate, expert_encoding, *maybe_layout);
}

tl::expected<draco::DataType, std::string>
pointFieldTypeToDracoType(const sensor_msgs::msg::PointField::_datatype_type datatype)
{
  switch (datatype) {
    case sensor_msgs::msg::PointField::BOOL:
      return draco::DT_BOOL;
    case sensor_msgs::msg::PointField::INT8:
      return draco::DT_INT8;
    case sensor_msgs::msg::PointField::UINT8:
      return draco::DT_UINT8;
    case sensor_msgs::msg::PointField::INT16:
      return draco::DT_INT16;
    case sensor_msgs::msg::PointField::UINT16:
      return draco::DT_UINT16;
    case sensor_msgs::msg::PointField::INT32:
      return draco::DT_INT32;
    case sensor_msgs::msg::PointField::UINT32:
      return draco::DT_UINT32;
    case sensor_msgs::msg::PointField::FLOAT32:
      return draco::DT_FLOAT32;
    case sensor_msgs::msg::PointField::INT64:
      return draco::DT_INT64;
    case sensor_msgs::msg::PointField::UINT64:
      return draco::DT_UINT64;
    case sensor_msgs::msg::PointField::FLOAT64:
      return draco::DT_FLOAT64;
    default:
      return tl::make_unexpected("Invalid data type in PointCloud2 to Draco conversion");
  }
}

tl::expected<std::unique_ptr<draco::PointCloud>, std::string> DracoPublisher::convertPC2toDraco(
  const sensor_msgs::msg::PointCloud2 & PC2, const std::string & topic, bool deduplicate,
  bool expert_encoding, const point_cloud_interfaces::PointCloud2Layout & layout) const
{
  // object for conversion into Draco Point Cloud format
  draco::PointCloudBuilder builder;
  // number of points in point cloud, computed in a wide enough type
  const uint64_t number_of_points = layout.declared_points;
  // initialize builder object, requires prior knowledge of point cloud size for buffer allocation
  builder.Start(static_cast<unsigned int>(number_of_points));
  // vector to hold IDs of attributes for builder object
  std::vector<int> att_ids;

  // initialize to invalid
  draco::GeometryAttribute::Type attribute_type = draco::GeometryAttribute::INVALID;
  draco::DataType attribute_data_type = draco::DT_INVALID;

  // tracks if rgb/rgba was encountered (4 colors saved as one variable,
  bool rgba_tweak = false;
  bool rgba_tweak_64bit = false;

  // tracks if all necessary parameters were set for expert encoder
  bool expert_settings_ok = true;

  std::string expert_attribute_data_type;

  // fill in att_ids with attributes from PointField[] fields
  for (const auto & field : PC2.fields) {
    if (expert_encoding) {  // find attribute type in user specified parameters
      rgba_tweak = false;
      if (getParam(
          topic + "/attribute_mapping/attribute_type/" + field.name,
          expert_attribute_data_type))
      {
        if (expert_attribute_data_type == "POSITION") {  // if data type is POSITION
          attribute_type = draco::GeometryAttribute::POSITION;
        } else if (expert_attribute_data_type == "NORMAL") {  // if data type is NORMAL
          attribute_type = draco::GeometryAttribute::NORMAL;
        } else if (expert_attribute_data_type == "COLOR") {  // if data type is COLOR
          attribute_type = draco::GeometryAttribute::COLOR;
          getParam(topic + "/attribute_mapping/rgba_tweak/" + field.name, rgba_tweak);
        } else if (expert_attribute_data_type == "TEX_COORD") {  // if data type is TEX_COORD
          attribute_type = draco::GeometryAttribute::TEX_COORD;
        } else if (expert_attribute_data_type == "GENERIC") {  // if data type is GENERIC
          attribute_type = draco::GeometryAttribute::GENERIC;
        } else {
          RCLCPP_ERROR_STREAM(
            getLogger(), "Attribute data type not recognized for " + field.name + " field entry. "
            "Using regular type recognition instead.");
          expert_settings_ok = false;
        }
      } else {
        RCLCPP_ERROR_STREAM(
          getLogger(), "Attribute data type not specified for " + field.name + " field entry."
          "Using regular type recognition instead.");
        RCLCPP_INFO_STREAM(
          getLogger(), "To set attribute type for " + field.name + " field entry, set " + topic +
          "/attribute_mapping/attribute_type/" + field.name);
        expert_settings_ok = false;
      }
    }

    // find attribute type in recognized names
    if ((!expert_encoding) || (!expert_settings_ok)) {
      rgba_tweak = kColorFieldNames.contains(field.name);
      attribute_type = draco::GeometryAttribute::GENERIC;
      const auto & it = attributeTypes.find(field.name);
      if (it != attributeTypes.end()) {
        attribute_type = it->second;
      }
    }

    const auto maybe_attribute_data_type = pointFieldTypeToDracoType(field.datatype);
    if (!maybe_attribute_data_type) {
      return tl::make_unexpected(maybe_attribute_data_type.error());
    }
    attribute_data_type = *maybe_attribute_data_type;

    const auto maybe_field_size = point_cloud_interfaces::sizeOfPointFieldType(field.datatype);
    if (!maybe_field_size) {
      return tl::make_unexpected(maybe_field_size.error());
    }

    const auto field_size = *maybe_field_size;

    rgba_tweak_64bit = field_size == 8;

    // The color tweak stores 4 bytes per color (8 with the 64-bit tweak), so a color field
    // narrower per component than that cannot carry the tweaked attribute. Encode such a
    // field as a regular attribute instead of rejecting the whole cloud.
    if (rgba_tweak && field_size < static_cast<uint64_t>(rgba_tweak_64bit ? 8 : 4)) {
      rgba_tweak = false;
    }

    // number of components of the Draco attribute. Draco stores it in a signed 8-bit field,
    // so a larger count would be silently truncated to a much smaller attribute.
    const uint64_t num_components = rgba_tweak ? 4 * static_cast<uint64_t>(field.count) :
      static_cast<uint64_t>(field.count);

    if (num_components == 0 || num_components > 127) {
      return tl::make_unexpected(
        "Field " + field.name + " has an invalid number of components for a Draco attribute.");
    }

    // number of bytes the attribute occupies in a point, and also the number of bytes that
    // SetAttributeValuesForAllPoints() reads from every point
    const uint64_t attribute_size = rgba_tweak ?
      num_components * static_cast<uint64_t>(rgba_tweak_64bit ? 2 : 1) :
      num_components * static_cast<uint64_t>(field_size);

    // An empty cloud carries no data, so the checks below are meaningless for it and the
    // buffer may legitimately be shorter than a single point.
    if (number_of_points > 0) {
      const uint64_t point_step = PC2.point_step;
      // the field has to be a part of every point, without overlapping the next one
      if (attribute_size > point_step || field.offset > point_step - attribute_size) {
        return tl::make_unexpected("Field " + field.name + " does not fit into the point step.");
      }

      const auto maybe_field_width = point_cloud_interfaces::sizeOfPointField(field);
      if (!maybe_field_width) {
        return tl::make_unexpected(maybe_field_width.error());
      }
      // the attribute has to fit into its field
      if (attribute_size > *maybe_field_width) {
        return tl::make_unexpected(
          "Field " + field.name + " is too narrow for its Draco attribute.");
      }

      // and the attribute of the last point has to be a part of the delivered buffer
      if ((number_of_points - 1) * point_step + field.offset + attribute_size > PC2.data.size()) {
        return tl::make_unexpected(
          "Field " + field.name + " does not fit into the point cloud data.");
      }
    }

    // add attribute to point cloud builder
    if (rgba_tweak) {
      // attribute is rgb/rgba color
      if (rgba_tweak_64bit) {
        // attribute data type is 64bits long, each color is encoded in 16bits
        att_ids.push_back(builder.AddAttribute(attribute_type, 4 * field.count, draco::DT_UINT16));
      } else {
        // attribute data type is 32bits long, each color is encoded in 8bits
        att_ids.push_back(builder.AddAttribute(attribute_type, 4 * field.count, draco::DT_UINT8));
      }
    } else {
      // attribute is not rgb/rgba color, this is the default behavior
      att_ids.push_back(builder.AddAttribute(attribute_type, field.count, attribute_data_type));
    }
    // Set attribute values for the last added attribute
    if (att_ids.empty() || att_ids.back() < 0 || attribute_data_type == draco::DT_INVALID) {
      return tl::make_unexpected("Failed to add field " + field.name + " as a Draco attribute.");
    }
    if (number_of_points > 0) {
      builder.SetAttributeValuesForAllPoints(
        static_cast<int>(att_ids.back()), PC2.data.data() + field.offset, PC2.point_step);
    }
  }
  // finalize point cloud *** builder.Finalize(bool deduplicate) ***
  std::unique_ptr<draco::PointCloud> pc = builder.Finalize(deduplicate);

  if (pc == nullptr) {
    return tl::make_unexpected(
      "Conversion from sensor_msgs::msg::PointCloud2 to Draco::PointCloud failed");
  }

  // add metadata to point cloud
  std::unique_ptr<draco::GeometryMetadata> metadata = std::make_unique<draco::GeometryMetadata>();

  if (deduplicate) {
    metadata->AddEntryInt("deduplicate", 1);  // deduplication=true flag
  } else {
    metadata->AddEntryInt("deduplicate", 0);  // deduplication=false flag
  }
  pc->AddMetadata(std::move(metadata));

  if ((pc->num_points() != number_of_points) && !deduplicate) {
    return tl::make_unexpected(
      "Number of points in Draco::PointCloud differs from sensor_msgs::msg::PointCloud2!");
  }

  return std::move(pc);  // std::move() has to be here for GCC 7
}

static cras::CloudFilter<float> IsFiniteFloat =
  [](const auto x_it, const auto y_it, const auto z_it, const auto) {
    return std::isfinite(*x_it) && std::isfinite(*y_it) && std::isfinite(*z_it);
  };

static cras::CloudFilter<double> IsFiniteDouble =
  [](const auto x_it, const auto y_it, const auto z_it, const auto) {
    return std::isfinite(*x_it) && std::isfinite(*y_it) && std::isfinite(*z_it);
  };

DracoPublisher::TypedEncodeResult DracoPublisher::encodeTyped(
  const sensor_msgs::msg::PointCloud2 & raw) const
{
  // The metadata has to describe a layout that the delivered data actually covers.
  auto layout = point_cloud_interfaces::validatePointCloud2(raw);
  if (!layout) {
    return tl::make_unexpected(layout.error());
  }

  const auto draco_max_index = std::numeric_limits<draco::PointIndex::ValueType>::max();
  static_assert(draco_max_index <= std::numeric_limits<uint64_t>::max());

  // number of points must be representable by the Draco point cloud
  if (static_cast<uint64_t>(raw.width) * raw.height > static_cast<uint64_t>(draco_max_index)) {
    return tl::make_unexpected("Point cloud has too many points to be encoded by Draco.");
  }

  // Both the conversion and the invalid-point filter read points with point_step as their
  // stride. Repack padded rows before filtering so the filter cannot mistake padding for points.
  sensor_msgs::msg::PointCloud2 rawPacked;
  const sensor_msgs::msg::PointCloud2 * rawInput = &raw;
  if (static_cast<uint64_t>(raw.row_step) > layout->unpadded_row_step) {
    try {
      copyCloudMetadata(rawPacked, raw);
      rawPacked.data.resize(layout->unpadded_bytes);
      const auto row_bytes = static_cast<size_t>(layout->unpadded_row_step);
      if (row_bytes > 0) {
        for (uint32_t row = 0; row < raw.height; ++row) {
          memcpy(
            rawPacked.data.data() + static_cast<size_t>(row) * row_bytes,
            raw.data.data() + static_cast<size_t>(row) * raw.row_step, row_bytes);
        }
      }
      rawPacked.row_step = static_cast<uint32_t>(row_bytes);
    } catch (const std::exception & e) {
      return tl::make_unexpected(std::string("Draco: could not repack point cloud: ") + e.what());
    }
    rawInput = &rawPacked;
    layout = point_cloud_interfaces::validatePointCloud2(rawPacked);
    if (!layout) {
      return tl::make_unexpected(layout.error());
    }
  }
  const sensor_msgs::msg::PointCloud2 & rawPackedInput = *rawInput;

  // Remove invalid points if the cloud contains them - draco cannot cope with them
  sensor_msgs::msg::PointCloud2::SharedPtr rawCleaned;
  if (!rawPackedInput.is_dense) {
    std::unordered_set<uint8_t> field_types;
    for (const char * name : {"x", "y", "z"}) {
      if (!cras::hasField(rawPackedInput, name)) {
        return tl::make_unexpected(
          "Cannot remove invalid points from a point cloud without x, y, and z fields.");
      }
      const auto & field = cras::getField(rawPackedInput, name);
      field_types.insert(field.datatype);
    }
    if (field_types.size() != 1) {
      return tl::make_unexpected("Field x, y, and z must have the same datatype");
    }

    rawCleaned = std::make_shared<sensor_msgs::msg::PointCloud2>();
    const auto field_type = *field_types.begin();
    switch (field_type) {
      case PointField::FLOAT32:
        cras::createFilteredCloud(rawPackedInput, *rawCleaned, false, IsFiniteFloat);
        break;
      case PointField::FLOAT64:
        cras::createFilteredCloud(rawPackedInput, *rawCleaned, false, IsFiniteDouble);
        break;
      default:
        return tl::make_unexpected("Fields x, y, and z must be FLOAT32 or FLOAT64");
    }

    layout = point_cloud_interfaces::validatePointCloud2(*rawCleaned);
    if (!layout) {
      return tl::make_unexpected(layout.error());
    }
  }

  const sensor_msgs::msg::PointCloud2 * rawDense = rawPackedInput.is_dense ?
    &rawPackedInput : rawCleaned.get();

  // Compressed message
  point_cloud_interfaces::msg::CompressedPointCloud2 compressed;

  copyCloudMetadata(compressed, *rawDense);

  auto res = convertPC2toDraco(
    *rawDense, base_topic_, config_.deduplicate,
    config_.expert_attribute_types, *layout);
  if (!res) {
    return tl::make_unexpected(res.error());
  }

  const auto & pc = res.value();

  if (config_.deduplicate) {
    compressed.height = 1;
    compressed.width = pc->num_points();
    compressed.row_step = compressed.width * compressed.point_step;
    compressed.is_dense = true;
  }

  draco::EncoderBuffer encode_buffer;

  // tracks if all necessary parameters were set for expert encoder
  bool expert_settings_ok = true;

  // expert encoder
  if (config_.expert_quantization) {
    draco::ExpertEncoder expert_encoder(*pc);
    expert_encoder.SetSpeedOptions(config_.encode_speed, config_.decode_speed);

    // default
    if ((config_.encode_method == 0) && (!config_.force_quantization)) {
      // let draco handle method selection
    } else if ((config_.encode_method == 1) || (config_.force_quantization)) {
      // force kd tree
      if (config_.force_quantization) {
        // keep track of which attribute is being processed
        int att_id = 0;
        int attribute_quantization_bits;

        for (const auto & field : rawDense->fields) {
          if (getParam(
              base_topic_ + "/attribute_mapping/quantization_bits/" + field.name,
              attribute_quantization_bits))
          {
            expert_encoder.SetAttributeQuantization(att_id, attribute_quantization_bits);
          } else {
            RCLCPP_ERROR_STREAM(
              getLogger(), "Attribute quantization not specified for " + field.name +
              " field entry. Using regular encoder instead.");
            RCLCPP_INFO_STREAM(
              getLogger(), "To set quantization for " + field.name + " field entry, set " +
              base_topic_ + "/attribute_mapping/quantization_bits/" + field.name);
            expert_settings_ok = false;
          }
          att_id++;
        }
      }
      expert_encoder.SetEncodingMethod(draco::POINT_CLOUD_KD_TREE_ENCODING);
    } else {
      // force sequential encoding
      expert_encoder.SetEncodingMethod(draco::POINT_CLOUD_SEQUENTIAL_ENCODING);
    }

    // encodes point cloud and raises error if encoding fails
    // draco::Status status = encoder.EncodePointCloudToBuffer(*pc, &encode_buffer);
    draco::Status status = expert_encoder.EncodeToBuffer(&encode_buffer);

    if (status.code() != 0) {
      // TODO(anyone): Fix with proper format
      return tl::make_unexpected(
        std::format(
          "Draco encoder returned code {}: {}.",
          static_cast<int>(status.code()), status.error_msg()));
    }
  }
  // expert encoder end
  // regular encoder
  if ((!config_.expert_quantization) || (!expert_settings_ok)) {
    draco::Encoder encoder;
    encoder.SetSpeedOptions(config_.encode_speed, config_.decode_speed);

    // default
    if ((config_.encode_method == 0) && (!config_.force_quantization)) {
      // let draco handle method selection
    } else if ((config_.encode_method == 1) || (config_.force_quantization)) {
      // force kd tree
      if (config_.force_quantization) {
        encoder.SetAttributeQuantization(
          draco::GeometryAttribute::POSITION,
          config_.quantization_POSITION);
        encoder.SetAttributeQuantization(
          draco::GeometryAttribute::NORMAL,
          config_.quantization_NORMAL);
        encoder.SetAttributeQuantization(
          draco::GeometryAttribute::COLOR,
          config_.quantization_COLOR);
        encoder.SetAttributeQuantization(
          draco::GeometryAttribute::TEX_COORD,
          config_.quantization_TEX_COORD);
        encoder.SetAttributeQuantization(
          draco::GeometryAttribute::GENERIC,
          config_.quantization_GENERIC);
      }
      encoder.SetEncodingMethod(draco::POINT_CLOUD_KD_TREE_ENCODING);
    } else {
      // force sequential encoding
      encoder.SetEncodingMethod(draco::POINT_CLOUD_SEQUENTIAL_ENCODING);
    }

    // encodes point cloud and raises error if encoding fails
    draco::Status status = encoder.EncodePointCloudToBuffer(*pc, &encode_buffer);

    if (!status.ok()) {
      return tl::make_unexpected(
        std::format(
          "Draco encoder returned code {}: {}.",
          static_cast<int>(status.code()), status.error_msg()));
    }
  }
  // regular encoder end

  uint32_t compressed_data_size = static_cast<uint32_t>(encode_buffer.size());
  auto cast_buffer = reinterpret_cast<const unsigned char *>(encode_buffer.data());
  compressed.compressed_data.assign(cast_buffer, cast_buffer + compressed_data_size);
  compressed.format = getTransportName();

  return compressed;
}

void DracoPublisher::registerPositionField(const std::string & field)
{
  attributeTypes[field] = POSITION;
}

void DracoPublisher::registerColorField(const std::string & field)
{
  attributeTypes[field] = COLOR;
}

void DracoPublisher::registerNormalField(const std::string & field)
{
  attributeTypes[field] = NORMAL;
}

}  // namespace draco_point_cloud_transport
