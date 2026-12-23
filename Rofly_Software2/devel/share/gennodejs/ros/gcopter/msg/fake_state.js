// Auto-generated. Do not edit!

// (in-package gcopter.msg)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;
let std_msgs = _finder('std_msgs');

//-----------------------------------------------------------

class fake_state {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.header = null;
      this.posY = null;
      this.velY = null;
      this.accY = null;
      this.thr = null;
      this.quat = null;
      this.omg = null;
    }
    else {
      if (initObj.hasOwnProperty('header')) {
        this.header = initObj.header
      }
      else {
        this.header = new std_msgs.msg.Header();
      }
      if (initObj.hasOwnProperty('posY')) {
        this.posY = initObj.posY
      }
      else {
        this.posY = [];
      }
      if (initObj.hasOwnProperty('velY')) {
        this.velY = initObj.velY
      }
      else {
        this.velY = [];
      }
      if (initObj.hasOwnProperty('accY')) {
        this.accY = initObj.accY
      }
      else {
        this.accY = [];
      }
      if (initObj.hasOwnProperty('thr')) {
        this.thr = initObj.thr
      }
      else {
        this.thr = 0.0;
      }
      if (initObj.hasOwnProperty('quat')) {
        this.quat = initObj.quat
      }
      else {
        this.quat = [];
      }
      if (initObj.hasOwnProperty('omg')) {
        this.omg = initObj.omg
      }
      else {
        this.omg = [];
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type fake_state
    // Serialize message field [header]
    bufferOffset = std_msgs.msg.Header.serialize(obj.header, buffer, bufferOffset);
    // Serialize message field [posY]
    bufferOffset = _arraySerializer.float64(obj.posY, buffer, bufferOffset, null);
    // Serialize message field [velY]
    bufferOffset = _arraySerializer.float64(obj.velY, buffer, bufferOffset, null);
    // Serialize message field [accY]
    bufferOffset = _arraySerializer.float64(obj.accY, buffer, bufferOffset, null);
    // Serialize message field [thr]
    bufferOffset = _serializer.float64(obj.thr, buffer, bufferOffset);
    // Serialize message field [quat]
    bufferOffset = _arraySerializer.float64(obj.quat, buffer, bufferOffset, null);
    // Serialize message field [omg]
    bufferOffset = _arraySerializer.float64(obj.omg, buffer, bufferOffset, null);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type fake_state
    let len;
    let data = new fake_state(null);
    // Deserialize message field [header]
    data.header = std_msgs.msg.Header.deserialize(buffer, bufferOffset);
    // Deserialize message field [posY]
    data.posY = _arrayDeserializer.float64(buffer, bufferOffset, null)
    // Deserialize message field [velY]
    data.velY = _arrayDeserializer.float64(buffer, bufferOffset, null)
    // Deserialize message field [accY]
    data.accY = _arrayDeserializer.float64(buffer, bufferOffset, null)
    // Deserialize message field [thr]
    data.thr = _deserializer.float64(buffer, bufferOffset);
    // Deserialize message field [quat]
    data.quat = _arrayDeserializer.float64(buffer, bufferOffset, null)
    // Deserialize message field [omg]
    data.omg = _arrayDeserializer.float64(buffer, bufferOffset, null)
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += std_msgs.msg.Header.getMessageSize(object.header);
    length += 8 * object.posY.length;
    length += 8 * object.velY.length;
    length += 8 * object.accY.length;
    length += 8 * object.quat.length;
    length += 8 * object.omg.length;
    return length + 28;
  }

  static datatype() {
    // Returns string type for a message object
    return 'gcopter/fake_state';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '69bfb45b153cee5fae27401abcf21bb3';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    std_msgs/Header header
    
    float64[] posY
    float64[] velY
    float64[] accY
    
    float64 thr
    float64[] quat
    float64[] omg
    
    ================================================================================
    MSG: std_msgs/Header
    # Standard metadata for higher-level stamped data types.
    # This is generally used to communicate timestamped data 
    # in a particular coordinate frame.
    # 
    # sequence ID: consecutively increasing ID 
    uint32 seq
    #Two-integer timestamp that is expressed as:
    # * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')
    # * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')
    # time-handling sugar is provided by the client library
    time stamp
    #Frame this data is associated with
    string frame_id
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new fake_state(null);
    if (msg.header !== undefined) {
      resolved.header = std_msgs.msg.Header.Resolve(msg.header)
    }
    else {
      resolved.header = new std_msgs.msg.Header()
    }

    if (msg.posY !== undefined) {
      resolved.posY = msg.posY;
    }
    else {
      resolved.posY = []
    }

    if (msg.velY !== undefined) {
      resolved.velY = msg.velY;
    }
    else {
      resolved.velY = []
    }

    if (msg.accY !== undefined) {
      resolved.accY = msg.accY;
    }
    else {
      resolved.accY = []
    }

    if (msg.thr !== undefined) {
      resolved.thr = msg.thr;
    }
    else {
      resolved.thr = 0.0
    }

    if (msg.quat !== undefined) {
      resolved.quat = msg.quat;
    }
    else {
      resolved.quat = []
    }

    if (msg.omg !== undefined) {
      resolved.omg = msg.omg;
    }
    else {
      resolved.omg = []
    }

    return resolved;
    }
};

module.exports = fake_state;
