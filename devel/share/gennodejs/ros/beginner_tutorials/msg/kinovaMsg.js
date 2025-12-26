// Auto-generated. Do not edit!

// (in-package beginner_tutorials.msg)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;

//-----------------------------------------------------------

class kinovaMsg {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.time = null;
      this.jointPos = null;
      this.kinova_X = null;
      this.kinova_Xd = null;
      this.kinova_axis = null;
      this.kinova_axisd = null;
      this.gripperPos = null;
      this.torque = null;
    }
    else {
      if (initObj.hasOwnProperty('time')) {
        this.time = initObj.time
      }
      else {
        this.time = 0.0;
      }
      if (initObj.hasOwnProperty('jointPos')) {
        this.jointPos = initObj.jointPos
      }
      else {
        this.jointPos = new Array(7).fill(0);
      }
      if (initObj.hasOwnProperty('kinova_X')) {
        this.kinova_X = initObj.kinova_X
      }
      else {
        this.kinova_X = new Array(3).fill(0);
      }
      if (initObj.hasOwnProperty('kinova_Xd')) {
        this.kinova_Xd = initObj.kinova_Xd
      }
      else {
        this.kinova_Xd = new Array(3).fill(0);
      }
      if (initObj.hasOwnProperty('kinova_axis')) {
        this.kinova_axis = initObj.kinova_axis
      }
      else {
        this.kinova_axis = new Array(3).fill(0);
      }
      if (initObj.hasOwnProperty('kinova_axisd')) {
        this.kinova_axisd = initObj.kinova_axisd
      }
      else {
        this.kinova_axisd = new Array(3).fill(0);
      }
      if (initObj.hasOwnProperty('gripperPos')) {
        this.gripperPos = initObj.gripperPos
      }
      else {
        this.gripperPos = 0.0;
      }
      if (initObj.hasOwnProperty('torque')) {
        this.torque = initObj.torque
      }
      else {
        this.torque = new Array(7).fill(0);
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type kinovaMsg
    // Serialize message field [time]
    bufferOffset = _serializer.float64(obj.time, buffer, bufferOffset);
    // Check that the constant length array field [jointPos] has the right length
    if (obj.jointPos.length !== 7) {
      throw new Error('Unable to serialize array field jointPos - length must be 7')
    }
    // Serialize message field [jointPos]
    bufferOffset = _arraySerializer.float32(obj.jointPos, buffer, bufferOffset, 7);
    // Check that the constant length array field [kinova_X] has the right length
    if (obj.kinova_X.length !== 3) {
      throw new Error('Unable to serialize array field kinova_X - length must be 3')
    }
    // Serialize message field [kinova_X]
    bufferOffset = _arraySerializer.float64(obj.kinova_X, buffer, bufferOffset, 3);
    // Check that the constant length array field [kinova_Xd] has the right length
    if (obj.kinova_Xd.length !== 3) {
      throw new Error('Unable to serialize array field kinova_Xd - length must be 3')
    }
    // Serialize message field [kinova_Xd]
    bufferOffset = _arraySerializer.float64(obj.kinova_Xd, buffer, bufferOffset, 3);
    // Check that the constant length array field [kinova_axis] has the right length
    if (obj.kinova_axis.length !== 3) {
      throw new Error('Unable to serialize array field kinova_axis - length must be 3')
    }
    // Serialize message field [kinova_axis]
    bufferOffset = _arraySerializer.float64(obj.kinova_axis, buffer, bufferOffset, 3);
    // Check that the constant length array field [kinova_axisd] has the right length
    if (obj.kinova_axisd.length !== 3) {
      throw new Error('Unable to serialize array field kinova_axisd - length must be 3')
    }
    // Serialize message field [kinova_axisd]
    bufferOffset = _arraySerializer.float64(obj.kinova_axisd, buffer, bufferOffset, 3);
    // Serialize message field [gripperPos]
    bufferOffset = _serializer.float32(obj.gripperPos, buffer, bufferOffset);
    // Check that the constant length array field [torque] has the right length
    if (obj.torque.length !== 7) {
      throw new Error('Unable to serialize array field torque - length must be 7')
    }
    // Serialize message field [torque]
    bufferOffset = _arraySerializer.float32(obj.torque, buffer, bufferOffset, 7);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type kinovaMsg
    let len;
    let data = new kinovaMsg(null);
    // Deserialize message field [time]
    data.time = _deserializer.float64(buffer, bufferOffset);
    // Deserialize message field [jointPos]
    data.jointPos = _arrayDeserializer.float32(buffer, bufferOffset, 7)
    // Deserialize message field [kinova_X]
    data.kinova_X = _arrayDeserializer.float64(buffer, bufferOffset, 3)
    // Deserialize message field [kinova_Xd]
    data.kinova_Xd = _arrayDeserializer.float64(buffer, bufferOffset, 3)
    // Deserialize message field [kinova_axis]
    data.kinova_axis = _arrayDeserializer.float64(buffer, bufferOffset, 3)
    // Deserialize message field [kinova_axisd]
    data.kinova_axisd = _arrayDeserializer.float64(buffer, bufferOffset, 3)
    // Deserialize message field [gripperPos]
    data.gripperPos = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [torque]
    data.torque = _arrayDeserializer.float32(buffer, bufferOffset, 7)
    return data;
  }

  static getMessageSize(object) {
    return 164;
  }

  static datatype() {
    // Returns string type for a message object
    return 'beginner_tutorials/kinovaMsg';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return 'aef6b569f53ed3af6d4185cdac52a173';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    float64 time
    float32[7] jointPos
    float64[3] kinova_X
    float64[3] kinova_Xd
    float64[3] kinova_axis
    float64[3] kinova_axisd
    float32 gripperPos
    float32[7] torque 
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new kinovaMsg(null);
    if (msg.time !== undefined) {
      resolved.time = msg.time;
    }
    else {
      resolved.time = 0.0
    }

    if (msg.jointPos !== undefined) {
      resolved.jointPos = msg.jointPos;
    }
    else {
      resolved.jointPos = new Array(7).fill(0)
    }

    if (msg.kinova_X !== undefined) {
      resolved.kinova_X = msg.kinova_X;
    }
    else {
      resolved.kinova_X = new Array(3).fill(0)
    }

    if (msg.kinova_Xd !== undefined) {
      resolved.kinova_Xd = msg.kinova_Xd;
    }
    else {
      resolved.kinova_Xd = new Array(3).fill(0)
    }

    if (msg.kinova_axis !== undefined) {
      resolved.kinova_axis = msg.kinova_axis;
    }
    else {
      resolved.kinova_axis = new Array(3).fill(0)
    }

    if (msg.kinova_axisd !== undefined) {
      resolved.kinova_axisd = msg.kinova_axisd;
    }
    else {
      resolved.kinova_axisd = new Array(3).fill(0)
    }

    if (msg.gripperPos !== undefined) {
      resolved.gripperPos = msg.gripperPos;
    }
    else {
      resolved.gripperPos = 0.0
    }

    if (msg.torque !== undefined) {
      resolved.torque = msg.torque;
    }
    else {
      resolved.torque = new Array(7).fill(0)
    }

    return resolved;
    }
};

module.exports = kinovaMsg;
