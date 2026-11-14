#pragma once

#include "rclcpp/rclcpp.hpp"
#include <sys/stat.h>
#include <unistd.h>
#include <iostream>
#include <locale> // For std::tolower
#include <cstdlib> // For exit function

#include <rcl/rcl.h>
#include <rmw/rmw.h>
#include <rmw/serialized_message.h>
#include <rosidl_typesupport_cpp/message_type_support.hpp>
#include <rosidl_typesupport_c/type_support_map.h>
#include <rcutils/allocator.h>



#include <boost/archive/text_oarchive.hpp>
#include <boost/archive/text_iarchive.hpp>

class Utility
{
public:
  static double StampToSec(builtin_interfaces::msg::Time stamp)
  {
    double seconds = stamp.sec + (stamp.nanosec * pow(10,-9));
    return seconds;
  }

  template<typename T>
  static void CompareTwoSerializedObjects(const T* pObj1, const T* pObj2)
  {

    // save data to archive
    {
        std::string msg;
        std::ostringstream os;
        boost::archive::text_oarchive oa(os);
        // write class instance to archive
        oa << pObj1;
        msg = os.str();
      // archive and stream closed when destructors are called
        std::ostringstream os2;
        boost::archive::text_oarchive oa2(os2);
        // write class instance to archive
        oa2 << pObj2;
        std::string msg2;
        msg2 = os2.str();
        std::cout << "Obj1.compare(Obj2) --------------------------- "<< msg.compare(msg2) << std::endl;
        //std::cout << std::endl;
        //std::cout << msg << std::endl;
        //std::cout << msg2 << std::endl;
        //std::cout << std::endl;
    }
    exit(1);
  }

  // Works only on Linux
  static bool createDirectory(const std::string& path) {
    struct stat info;
    if (stat(path.c_str(), &info) != 0) {
      if (mkdir(path.c_str(), S_IRWXU | S_IRWXG | S_IROTH | S_IXOTH) == 0) {
        std::cout << "Directory created: " << path << std::endl;
        return true;
      } else {
        std::cerr << "Failed to create directory: " << path << std::endl;
        return false;
      }
    } else if (info.st_mode & S_IFDIR) {
      std::cout << "Directory already exists: " << path << std::endl;
      return true;
    } else {
      std::cerr << "Not a directory: " << path << std::endl;
      return false;
    }
  }
  
  // Check the user given visualization parameter (can be used for others)
  static bool checkTrueFalse(const std::string& str) {
    std::string lowercaseStr;
    
    for (char ch : str) {
      lowercaseStr += std::tolower(ch); // Convert the string to lowercase
    }

    if (lowercaseStr == "true") {
      return true; // Return 0 for true
    } else if (lowercaseStr == "false") {
      return false; // Return 0 for false
    } else {
      std::cout << "Parameter is not boolean; exit..." << std::endl;
      exit(1);
    }
  }



  template<typename MessageT>
  static size_t calculate_serialized_length(MessageT & message)
  {
      // Get C type support handle using template
      const rosidl_message_type_support_t * ts = rosidl_typesupport_cpp::get_message_type_support_handle<MessageT>();

      // Allocate serialized message buffer
      rmw_serialized_message_t serialized_msg = rmw_get_zero_initialized_serialized_message();
      rcutils_allocator_t allocator = rcutils_get_default_allocator();
      rmw_ret_t ret = rmw_serialized_message_init(&serialized_msg, 0, &allocator);

      if (ret != RMW_RET_OK) {
          std::cerr << "Failed to initialize serialized message: " << rmw_get_error_string().str << std::endl;
          return -1;
      }

      // Serialize
      ret = rmw_serialize(&message, ts, &serialized_msg);
      if (ret != RMW_RET_OK) {
          std::cerr << "Failed to serialize message: " << rmw_get_error_string().str << std::endl;
          rmw_serialized_message_fini(&serialized_msg);
          return -1;
      }

      size_t length = static_cast<int>(serialized_msg.buffer_length);

      // Clean up
      rmw_serialized_message_fini(&serialized_msg);

      return length;
  }
};
