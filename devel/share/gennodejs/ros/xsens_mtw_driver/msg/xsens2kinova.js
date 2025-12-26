// Auto-generated. Do not edit!

// (in-package xsens_mtw_driver.msg)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;

//-----------------------------------------------------------

class xsens2kinova {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.position = null;
      this.attitude = null;
      this.velocity_pos = null;
      this.velocity_att = null;
    }
    else {
      if (initObj.hasOwnProperty('position')) {
        this.position = initObj.position
      }
      else {
        this.position = new Array(3).fill(0);
      }
      if (initObj.hasOwnProperty('attitude')) {
        this.attitude = initObj.attitude
      }
      else {
        this.attitude = new Array(3).fill(0);
      }
      if (initObj.hasOwnProperty('velocity_pos')) {
        this.velocity_pos = initObj.velocity_pos
      }
      else {
        this.velocity_pos = new Array(3).fill(0);
      }
      if (initObj.hasOwnProperty('velocity_att')) {
        this.velocity_att = initObj.velocity_att
      }
      else {
        this.velocity_att = new Array(3).fill(0);
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type xsens2kinova
    // Check that the constant length array field [position] has the right length
    if (obj.position.length !== 3) {
      throw new Error('Unable to serialize array field position - length must be 3')
    }
    // Serialize message field [position]
    bufferOffset = _arraySerializer.float64(obj.position, buffer, bufferOffset, 3);
    // Check that the constant length array field [attitude] has the right length
    if (obj.attitude.length !== 3) {
      throw new Error('Unable to serialize array field attitude - length must be 3')
    }
    // Serialize message field [attitude]
    bufferOffset = _arraySerializer.float64(obj.attitude, buffer, bufferOffset, 3);
    // Check that the constant length array field [velocity_pos] has the right length
    if (obj.velocity_pos.length !== 3) {
      throw new Error('Unable to serialize array field velocity_pos - length must be 3')
    }
    // Serialize message field [velocity_pos]
    bufferOffset = _arraySerializer.float64(obj.velocity_pos, buffer, bufferOffset, 3);
    // Check that the constant length array field [velocity_att] has the right length
    if (obj.velocity_att.length !== 3) {
      throw new Error('Unable to serialize array field velocity_att - length must be 3')
    }
    // Serialize message field [velocity_att]
    bufferOffset = _arraySerializer.float64(obj.velocity_att, buffer, bufferOffset, 3);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type xsens2kinova
    let len;
    let data = new xsens2kinova(null);
    // Deserialize message field [position]
    data.position = _arrayDeserializer.float64(buffer, bufferOffset, 3)
    // Deserialize message field [attitude]
    data.attitude = _arrayDeserializer.float64(buffer, bufferOffset, 3)
    // Deserialize message field [velocity_pos]
    data.velocity_pos = _arrayDeserializer.float64(buffer, bufferOffset, 3)
    // Deserialize message field [velocity_att]
    data.velocity_att = _arrayDeserializer.float64(buffer, bufferOffset, 3)
    return data;
  }

  static getMessageSize(object) {
    return 96;
  }

  static datatype() {
    // Returns string type for a message object
    return 'xsens_mtw_driver/xsens2kinova';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return 'd528795cb9e5d6ca194ab33995c35df5';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    float64[3] position
    float64[3] attitude
    float64[3] velocity_pos
    float64[3] velocity_att
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new xsens2kinova(null);
    if (msg.position !== undefined) {
      resolved.position = msg.position;
    }
    else {
      resolved.position = new Array(3).fill(0)
    }

    if (msg.attitude !== undefined) {
      resolved.attitude = msg.attitude;
    }
    else {
      resolved.attitude = new Array(3).fill(0)
    }

    if (msg.velocity_pos !== undefined) {
      resolved.velocity_pos = msg.velocity_pos;
    }
    else {
      resolved.velocity_pos = new Array(3).fill(0)
    }

    if (msg.velocity_att !== undefined) {
      resolved.velocity_att = msg.velocity_att;
    }
    else {
      resolved.velocity_att = new Array(3).fill(0)
    }

    return resolved;
    }
};

module.exports = xsens2kinova;
