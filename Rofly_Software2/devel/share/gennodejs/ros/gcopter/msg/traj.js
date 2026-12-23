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

class traj {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.header = null;
      this.traj_start_time = null;
      this.innerpoints = null;
      this.t_pts = null;
      this.init_p = null;
      this.init_v = null;
      this.init_a = null;
      this.tail_p = null;
      this.tail_v = null;
      this.tail_a = null;
    }
    else {
      if (initObj.hasOwnProperty('header')) {
        this.header = initObj.header
      }
      else {
        this.header = new std_msgs.msg.Header();
      }
      if (initObj.hasOwnProperty('traj_start_time')) {
        this.traj_start_time = initObj.traj_start_time
      }
      else {
        this.traj_start_time = {secs: 0, nsecs: 0};
      }
      if (initObj.hasOwnProperty('innerpoints')) {
        this.innerpoints = initObj.innerpoints
      }
      else {
        this.innerpoints = [];
      }
      if (initObj.hasOwnProperty('t_pts')) {
        this.t_pts = initObj.t_pts
      }
      else {
        this.t_pts = [];
      }
      if (initObj.hasOwnProperty('init_p')) {
        this.init_p = initObj.init_p
      }
      else {
        this.init_p = [];
      }
      if (initObj.hasOwnProperty('init_v')) {
        this.init_v = initObj.init_v
      }
      else {
        this.init_v = [];
      }
      if (initObj.hasOwnProperty('init_a')) {
        this.init_a = initObj.init_a
      }
      else {
        this.init_a = [];
      }
      if (initObj.hasOwnProperty('tail_p')) {
        this.tail_p = initObj.tail_p
      }
      else {
        this.tail_p = [];
      }
      if (initObj.hasOwnProperty('tail_v')) {
        this.tail_v = initObj.tail_v
      }
      else {
        this.tail_v = [];
      }
      if (initObj.hasOwnProperty('tail_a')) {
        this.tail_a = initObj.tail_a
      }
      else {
        this.tail_a = [];
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type traj
    // Serialize message field [header]
    bufferOffset = std_msgs.msg.Header.serialize(obj.header, buffer, bufferOffset);
    // Serialize message field [traj_start_time]
    bufferOffset = _serializer.time(obj.traj_start_time, buffer, bufferOffset);
    // Serialize message field [innerpoints]
    bufferOffset = _arraySerializer.float64(obj.innerpoints, buffer, bufferOffset, null);
    // Serialize message field [t_pts]
    bufferOffset = _arraySerializer.float64(obj.t_pts, buffer, bufferOffset, null);
    // Serialize message field [init_p]
    bufferOffset = _arraySerializer.float64(obj.init_p, buffer, bufferOffset, null);
    // Serialize message field [init_v]
    bufferOffset = _arraySerializer.float64(obj.init_v, buffer, bufferOffset, null);
    // Serialize message field [init_a]
    bufferOffset = _arraySerializer.float64(obj.init_a, buffer, bufferOffset, null);
    // Serialize message field [tail_p]
    bufferOffset = _arraySerializer.float64(obj.tail_p, buffer, bufferOffset, null);
    // Serialize message field [tail_v]
    bufferOffset = _arraySerializer.float64(obj.tail_v, buffer, bufferOffset, null);
    // Serialize message field [tail_a]
    bufferOffset = _arraySerializer.float64(obj.tail_a, buffer, bufferOffset, null);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type traj
    let len;
    let data = new traj(null);
    // Deserialize message field [header]
    data.header = std_msgs.msg.Header.deserialize(buffer, bufferOffset);
    // Deserialize message field [traj_start_time]
    data.traj_start_time = _deserializer.time(buffer, bufferOffset);
    // Deserialize message field [innerpoints]
    data.innerpoints = _arrayDeserializer.float64(buffer, bufferOffset, null)
    // Deserialize message field [t_pts]
    data.t_pts = _arrayDeserializer.float64(buffer, bufferOffset, null)
    // Deserialize message field [init_p]
    data.init_p = _arrayDeserializer.float64(buffer, bufferOffset, null)
    // Deserialize message field [init_v]
    data.init_v = _arrayDeserializer.float64(buffer, bufferOffset, null)
    // Deserialize message field [init_a]
    data.init_a = _arrayDeserializer.float64(buffer, bufferOffset, null)
    // Deserialize message field [tail_p]
    data.tail_p = _arrayDeserializer.float64(buffer, bufferOffset, null)
    // Deserialize message field [tail_v]
    data.tail_v = _arrayDeserializer.float64(buffer, bufferOffset, null)
    // Deserialize message field [tail_a]
    data.tail_a = _arrayDeserializer.float64(buffer, bufferOffset, null)
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += std_msgs.msg.Header.getMessageSize(object.header);
    length += 8 * object.innerpoints.length;
    length += 8 * object.t_pts.length;
    length += 8 * object.init_p.length;
    length += 8 * object.init_v.length;
    length += 8 * object.init_a.length;
    length += 8 * object.tail_p.length;
    length += 8 * object.tail_v.length;
    length += 8 * object.tail_a.length;
    return length + 40;
  }

  static datatype() {
    // Returns string type for a message object
    return 'gcopter/traj';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '721d347f0d8b23c92d029e3afdc0e888';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    std_msgs/Header header
    
    time traj_start_time
    
    float64[] innerpoints
    float64[] t_pts
    
    float64[] init_p
    float64[] init_v
    float64[] init_a
    float64[] tail_p
    float64[] tail_v
    float64[] tail_a
    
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
    const resolved = new traj(null);
    if (msg.header !== undefined) {
      resolved.header = std_msgs.msg.Header.Resolve(msg.header)
    }
    else {
      resolved.header = new std_msgs.msg.Header()
    }

    if (msg.traj_start_time !== undefined) {
      resolved.traj_start_time = msg.traj_start_time;
    }
    else {
      resolved.traj_start_time = {secs: 0, nsecs: 0}
    }

    if (msg.innerpoints !== undefined) {
      resolved.innerpoints = msg.innerpoints;
    }
    else {
      resolved.innerpoints = []
    }

    if (msg.t_pts !== undefined) {
      resolved.t_pts = msg.t_pts;
    }
    else {
      resolved.t_pts = []
    }

    if (msg.init_p !== undefined) {
      resolved.init_p = msg.init_p;
    }
    else {
      resolved.init_p = []
    }

    if (msg.init_v !== undefined) {
      resolved.init_v = msg.init_v;
    }
    else {
      resolved.init_v = []
    }

    if (msg.init_a !== undefined) {
      resolved.init_a = msg.init_a;
    }
    else {
      resolved.init_a = []
    }

    if (msg.tail_p !== undefined) {
      resolved.tail_p = msg.tail_p;
    }
    else {
      resolved.tail_p = []
    }

    if (msg.tail_v !== undefined) {
      resolved.tail_v = msg.tail_v;
    }
    else {
      resolved.tail_v = []
    }

    if (msg.tail_a !== undefined) {
      resolved.tail_a = msg.tail_a;
    }
    else {
      resolved.tail_a = []
    }

    return resolved;
    }
};

module.exports = traj;
