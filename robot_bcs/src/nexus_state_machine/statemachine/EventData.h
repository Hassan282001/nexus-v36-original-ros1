#ifndef EVENT_DATA_H_
#define EVENT_DATA_H_
// Uncomment the include below the XALLOCATOR line to use the xallocator instead
// of the global heap. Any EventData, or derived class thereof, created with
// new/delete will be routed to the xallocator. See xallocator.h for more info.
// #include "xallocator.h"

/// @beief Unique state machine event data must inherit from this class.
class EventData
{
public:
    virtual ~EventData() {}
    // XALLOCATOR
};

typedef EventData NoEventData;

#endif