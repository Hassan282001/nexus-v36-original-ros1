#include "sevcon/sevcon_interpret_emcy_code.h"
#include "canopen/emcy_interpret.h"
#include "ros/console.h"

void sevcon_interpret_emcy_code(const std::vector<uint8_t> &v, uint8_t node_id)
{
    // interpret_emcy(v , (unsigned)node_id);

    uint16_t val = ((uint16_t)v[4] << 8) | v[3];

    switch (val)
    {
    // warning
    case 0x4481:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Handbrake Fault (warn) " << (unsigned)node_id);
        break;
    case 0x4541:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Fan Fault " << (unsigned)node_id);
        break;
    case 0x4542:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Low Oil / Device test waiting " << (unsigned)node_id);
        break;
    case 0x4543:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Hydraulic Filter " << (unsigned)node_id);
        break;
    case 0x4544:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Pump Current Low " << (unsigned)node_id);
        break;
    case 0x4545:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Isolation Fault " << (unsigned)node_id);
        break;
    case 0x4546:
        ROS_WARN_STREAM("[EMCY/SEVCON]: No Motor Speed Signal " << (unsigned)node_id);
        break;
    case 0x4547:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Tow Mode Active " << (unsigned)node_id);
        break;
    case 0x4548:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Steer Sensor warning " << (unsigned)node_id);
        break;
    case 0x4549:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Pulsed Enable signal not received " << (unsigned)node_id);
        break;
    case 0x454A:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Bridge Enable delayed warn " << (unsigned)node_id);
        break;
    case 0x454B:
        ROS_WARN_STREAM("[EMCY/SEVCON]: MOSFET s/c tests waiting " << (unsigned)node_id);
        break;
    case 0x454C:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Electrolyte Low Level " << (unsigned)node_id);
        break;
    case 0x454D:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Electrolyte Cutout Level " << (unsigned)node_id);
        break;
    case 0x454E:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Power Limit cutback (warning) " << (unsigned)node_id);
        break;
    case 0x4581:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Throttle Fault (warning) " << (unsigned)node_id);
        break;
    case 0x4582:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Safety Case 1 " << (unsigned)node_id);
        break;
    case 0x4583:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Safety Case 2 " << (unsigned)node_id);
        break;
    case 0x4584:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Analogue Output Over Current (warn) " << (unsigned)node_id);
        break;
    case 0x4585:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Analogue Output Off with Failsafe (warn) " << (unsigned)node_id);
        break;
    case 0x4586:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Analogue Output Over Temperature (warn) " << (unsigned)node_id);
        break;
    case 0x4587:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Analogue Output Under Current (warn) " << (unsigned)node_id);
        break;
    case 0x4588:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Analogue Output Short Circuit (warn) " << (unsigned)node_id);
        break;
    case 0x4589:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Analogue supply (warn) " << (unsigned)node_id);
        break;
    case 0x458A:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Seat (warning) " << (unsigned)node_id);
        break;
    case 0x458B:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Footbrake (warning) " << (unsigned)node_id);
        break;
    case 0x45C1:
        ROS_WARN_STREAM("[EMCY/SEVCON]: BDI (battery discharge) warning " << (unsigned)node_id);
        break;
    case 0x45C2:
        ROS_WARN_STREAM("[EMCY/SEVCON]: BDI (battery discharge) cutout " << (unsigned)node_id);
        break;
    case 0x45C3:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Low Battery cutout " << (unsigned)node_id);
        break;
    case 0x45C4:
        ROS_WARN_STREAM("[EMCY/SEVCON]: High Battery cutout " << (unsigned)node_id);
        break;
    case 0x45C5:
        ROS_WARN_STREAM("[EMCY/SEVCON]: High Capacitor cutout " << (unsigned)node_id);
        break;
    case 0x45C6:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Vbat below rated min " << (unsigned)node_id);
        break;
    case 0x45C7:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Vbat above rated max " << (unsigned)node_id);
        break;
    case 0x45C8:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Vcap above rated max " << (unsigned)node_id);
        break;
    case 0x45C9:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Vcap cutback for motoring torque " << (unsigned)node_id);
        break;
    case 0x45CA:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Vcap cutback for regen torque " << (unsigned)node_id);
        break;
    case 0x45CB:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Mains Under Voltage " << (unsigned)node_id);
        break;
    case 0x45CC:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Mains Over Voltage " << (unsigned)node_id);
        break;
    case 0x45CD:
        ROS_WARN_STREAM("[EMCY/SEVCON]: KL15 / KL30 Too Low " << (unsigned)node_id);
        break;
    case 0x45CE:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Vcap to Vkey (Vbat) difference " << (unsigned)node_id);
        break;
    case 0x4601:
        ROS_INFO_STREAM("[EMCY/SEVCON]: Device too cold " << (unsigned)node_id);
        break;
    case 0x4602:
        ROS_INFO_STREAM("[EMCY/SEVCON]: Device too hot " << (unsigned)node_id);
        break;
    case 0x4603:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Motor in thermal cutback " << (unsigned)node_id);
        break;
    case 0x4604:
        ROS_INFO_STREAM("[EMCY/SEVCON]: Motor too cold " << (unsigned)node_id);
        break;
    case 0x4605:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Motor Thermistor Wiring " << (unsigned)node_id);
        break;
    case 0x4681:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Unit in pre-operational " << (unsigned)node_id);
        break;
    case 0x4682:
        ROS_WARN_STREAM("[EMCY/SEVCON]: IO can't initialise " << (unsigned)node_id);
        break;
    case 0x4683:
        ROS_WARN_STREAM("[EMCY/SEVCON]: RPDO Timeout (warning) " << (unsigned)node_id);
        break;
    case 0x46C1:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Encoder Alignment Warning " << (unsigned)node_id);
        break;
    case 0x46C2:
        ROS_WARN_STREAM("[EMCY/SEVCON]: SinCos Tracking Warning " << (unsigned)node_id);
        break;
    case 0x46C3:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Fault Ride Through " << (unsigned)node_id);
        break;
    case 0x46C4:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Induction Motor Pull-Out Warning " << (unsigned)node_id);
        break;
    case 0x46C5:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Stator Resistance Error " << (unsigned)node_id);
        break;
    case 0x46C6:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Encoder PLL Deactivated (warning) " << (unsigned)node_id);
        break;
    case 0x4701:
        ROS_WARN_STREAM("[EMCY/SEVCON]: CAN warning " << (unsigned)node_id);
        break;
    case 0x4702:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Customer specific CAN protocol warning " << (unsigned)node_id);
        break;
    case 0x4741:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Scheduler stack overflow warning  " << (unsigned)node_id);
        break;
    case 0x4742:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Internal supply out of range warning " << (unsigned)node_id);
        break;
    case 0x4743:
        ROS_WARN_STREAM("[EMCY/SEVCON]: CAN Protocol error warning " << (unsigned)node_id);
        break;
    case 0x4781:
        ROS_WARN_STREAM("[EMCY/SEVCON]: CANopen anon EMCY level 1 " << (unsigned)node_id);
        break;
    case 0x4782:
        ROS_WARN_STREAM("[EMCY/SEVCON]: 24V Supply Low " << (unsigned)node_id);
        break;
    case 0x4783:
        ROS_WARN_STREAM("[EMCY/SEVCON]: 24V Supply High " << (unsigned)node_id);
        break;
    case 0x47C1:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Vehicle Service Required " << (unsigned)node_id);
        break;
    case 0x47C2:
        ROS_WARN_STREAM("[EMCY/SEVCON]: CAN bus off warning " << (unsigned)node_id);
        break;
    case 0x47C3:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Protocol CAN off warning " << (unsigned)node_id);
        break;
    case 0x47C4:
        ROS_WARN_STREAM("[EMCY/SEVCON]: CAN HPRX warning " << (unsigned)node_id);
        break;
    case 0x47C5:
        ROS_WARN_STREAM("[EMCY/SEVCON]: CAN HPTX warning " << (unsigned)node_id);
        break;
    case 0x47C6:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Interlock loop broken " << (unsigned)node_id);
        break;
    case 0x47C7:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Pump oil level low " << (unsigned)node_id);
        break;
    case 0x47C8:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Pump oil temperature " << (unsigned)node_id);
        break;
    case 0x47C9:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Active Short Circuit " << (unsigned)node_id);
        break;

    // drive inhibit
    case 0x4881:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Seat Fault " << (unsigned)node_id);
        break;
    case 0x4882:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Two Direction Fault " << (unsigned)node_id);
        break;
    case 0x4883:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: SRO Fault " << (unsigned)node_id);
        break;
    case 0x4884:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Sequence Fault " << (unsigned)node_id);
        break;
    case 0x4885:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: FS1 Recycle Fault " << (unsigned)node_id);
        break;
    case 0x4886:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Inch Fault " << (unsigned)node_id);
        break;
    case 0x4887:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Overload Fault " << (unsigned)node_id);
        break;
    case 0x4888:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Raised and Tilted Fault " << (unsigned)node_id);
        break;
    case 0x4889:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Pothole Fault " << (unsigned)node_id);
        break;
    case 0x488A:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Traction Inhibit Fault " << (unsigned)node_id);
        break;
    case 0x488B:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Illegal Mode Change Fault " << (unsigned)node_id);
        break;
    case 0x488C:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Tilt Sensor Fault " << (unsigned)node_id);
        break;
    case 0x488D:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Belly fault " << (unsigned)node_id);
        break;
    case 0x488E:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Momentary direction fault " << (unsigned)node_id);
        break;
    case 0x488F:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Sensorless Startup " << (unsigned)node_id);
        break;
    case 0x4941:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Motor Overspeed " << (unsigned)node_id);
        break;
    case 0x4942:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: PST Fault " << (unsigned)node_id);
        break;
    case 0x4943:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: PFC Fault " << (unsigned)node_id);
        break;
    case 0x4944:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Boost Fault " << (unsigned)node_id);
        break;
    case 0x4981:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Throttle Fault " << (unsigned)node_id);
        break;
    case 0x4982:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: E-Brake Wire off " << (unsigned)node_id);
        break;
    case 0x4983:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Direction Change " << (unsigned)node_id);
        break;
    case 0x49C1:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: ORFET fault " << (unsigned)node_id);
        break;
    case 0x49C2:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Entering Cutback " << (unsigned)node_id);
        break;
    case 0x4A01:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Cutback " << (unsigned)node_id);
        break;
    case 0x4A81:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: RPDO Timeout (drive inhibit) " << (unsigned)node_id);
        break;
    case 0x4B01:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: CAN off bus (drive inhibit) " << (unsigned)node_id);
        break;
    case 0x4B02:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Ren Data " << (unsigned)node_id);
        break;
    case 0x4B03:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: IO Data Error " << (unsigned)node_id);
        break;
    case 0x4B04:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Customer Protocol Error " << (unsigned)node_id);
        break;
    case 0x4B05:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: CAN protocol lost message 1 " << (unsigned)node_id);
        break;
    case 0x4B06:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: CAN protocol lost message 2 " << (unsigned)node_id);
        break;
    case 0x4B07:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: CAN protocol invalid signal 1 " << (unsigned)node_id);
        break;
    case 0x4B08:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: CAN protocol invalid signal 2 " << (unsigned)node_id);
        break;
    case 0x4B81:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: CANopen anon EMCY level 2 " << (unsigned)node_id);
        break;
    case 0x4B89:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Motor Overtemp " << (unsigned)node_id);
        break;
    case 0x4B8A:
        ROS_ERROR_STREAM("[EMCY/SEVCON]: Device Undertemperature " << (unsigned)node_id);
        break;

    // severe (fatal)
    case 0x4C41:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Too many slaves " << (unsigned)node_id);
        break;
    case 0x4C81:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: HVIL loop broken " << (unsigned)node_id);
        break;
    case 0x4D01:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Circuit Breaker Open " << (unsigned)node_id);
        break;
    case 0x4D02:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Circuit Breaker Welded " << (unsigned)node_id);
        break;
    case 0x4D03:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: DC Link Collapsed " << (unsigned)node_id);
        break;
    case 0x4D04:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Circuit Breaker Timeout " << (unsigned)node_id);
        break;
    case 0x4D41:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Motor Isolation Fault " << (unsigned)node_id);
        break;
    case 0x4D42:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Motor Open Circuit Fault " << (unsigned)node_id);
        break;
    case 0x4D43:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Motor stalled " << (unsigned)node_id);
        break;
    case 0x4D81:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Pin strapping failed " << (unsigned)node_id);
        break;
    case 0x4DC3:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Power Supply Critical " << (unsigned)node_id);
        break;
    case 0x4E81:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: RPDO Timeout (severe) " << (unsigned)node_id);
        break;
    case 0x4EC1:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Can't Establish Field Current " << (unsigned)node_id);
        break;
    case 0x4EC2:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Pulsing Disabled " << (unsigned)node_id);
        break;
    case 0x4F01:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Unexpected slave state " << (unsigned)node_id);
        break;
    case 0x4F02:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: EMCY send failed " << (unsigned)node_id);
        break;
    case 0x4F41:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Internal Fault " << (unsigned)node_id);
        break;
    case 0x4F42:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Out of memory " << (unsigned)node_id);
        break;
    case 0x4F43:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: General DSP error " << (unsigned)node_id);
        break;
    case 0x4F44:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Timer Failed " << (unsigned)node_id);
        break;
    case 0x4F45:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Queue Error " << (unsigned)node_id);
        break;
    case 0x4F46:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Scheduler Error " << (unsigned)node_id);
        break;
    case 0x4F47:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: DSP Heartbeat Error " << (unsigned)node_id);
        break;
    case 0x4F48:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: I/O SS Error " << (unsigned)node_id);
        break;
    case 0x4F49:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: GIO SS Error " << (unsigned)node_id);
        break;
    case 0x4F4A:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: LCM SS Error " << (unsigned)node_id);
        break;
    case 0x4F4B:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: LCP SS Error " << (unsigned)node_id);
        break;
    case 0x4F4C:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: OBD SS Error " << (unsigned)node_id);
        break;
    case 0x4F4D:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: VA SS Error " << (unsigned)node_id);
        break;
    case 0x4F4E:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: DMC SS Error " << (unsigned)node_id);
        break;
    case 0x4F4F:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: TracApp SS Error " << (unsigned)node_id);
        break;
    case 0x4F50:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: New Powerframe Detected " << (unsigned)node_id);
        break;
    case 0x4F51:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: DSP Not Detected " << (unsigned)node_id);
        break;
    case 0x4F52:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: DSP / IOP Comms Error " << (unsigned)node_id);
        break;
    case 0x4F53:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: App Manager SS Error " << (unsigned)node_id);
        break;
    case 0x4F54:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Autozero Range Error " << (unsigned)node_id);
        break;
    case 0x4F55:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: DSP parameter error " << (unsigned)node_id);
        break;
    case 0x4F56:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Motor in wrong direction " << (unsigned)node_id);
        break;
    case 0x4F57:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Motor stalled " << (unsigned)node_id);
        break;
    case 0x4F58:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: DCDC SS Error " << (unsigned)node_id);
        break;
    case 0x4F81:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: CANopen anon EMCY level 3 " << (unsigned)node_id);
        break;

    // very severe (fatal)
    case 0x5041:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Bad NVM Data " << (unsigned)node_id);
        break;
    case 0x5042:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: VPDO Out of Range " << (unsigned)node_id);
        break;
    case 0x5043:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Static Range Error " << (unsigned)node_id);
        break;
    case 0x5044:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Dynamic Range Error " << (unsigned)node_id);
        break;
    case 0x5045:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Auto-configuration Fault " << (unsigned)node_id);
        break;
    case 0x5046:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Voltage autoconfig error " << (unsigned)node_id);
        break;
    case 0x5081:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Invalid Steer Switches " << (unsigned)node_id);
        break;
    case 0x5101:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Line Contactor o/c " << (unsigned)node_id);
        break;
    case 0x5102:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Line Contactor welded " << (unsigned)node_id);
        break;
    case 0x5103:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Contactor Drive Fault " << (unsigned)node_id);
        break;
    case 0x5141:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Beltloader Fault " << (unsigned)node_id);
        break;
    case 0x5142:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Ren Signal " << (unsigned)node_id);
        break;
    case 0x5143:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: VERLOG " << (unsigned)node_id);
        break;
    case 0x514E:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Power Limit Cutback " << (unsigned)node_id);
        break;
    case 0x5181:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Digital Input Wire Off " << (unsigned)node_id);
        break;
    case 0x5182:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Analogue Input Wire Off " << (unsigned)node_id);
        break;
    case 0x5183:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Analogue Output Over Current " << (unsigned)node_id);
        break;
    case 0x5184:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Analogue Output On with No Failsafe " << (unsigned)node_id);
        break;
    case 0x5185:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Analogue Output Off with Failsafe " << (unsigned)node_id);
        break;
    case 0x5186:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Analogue Output Over Temperature " << (unsigned)node_id);
        break;
    case 0x5187:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Analogue Output Under Current " << (unsigned)node_id);
        break;
    case 0x5188:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Analogue Output Short Circuit " << (unsigned)node_id);
        break;
    case 0x51C1:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Power Supply Interrupt " << (unsigned)node_id);
        break;
    case 0x51C2:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Capacitor Precharge Failure " << (unsigned)node_id);
        break;
    case 0x51C3:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: KL15/30 Too High " << (unsigned)node_id);
        break;
    case 0x5201:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Heatsink / device overtemp " << (unsigned)node_id);
        break;
    case 0x52C1:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Encoder Fault " << (unsigned)node_id);
        break;
    case 0x52C2:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Motor Overcurrent Fault " << (unsigned)node_id);
        break;
    case 0x52C3:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Current Control Fault " << (unsigned)node_id);
        break;
    case 0x52C4:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Motor Overspeed Fault " << (unsigned)node_id);
        break;
    case 0x52C5:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Encoder Alignment Severe " << (unsigned)node_id);
        break;
    case 0x52C6:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: di / dt fault (suspected s/c) " << (unsigned)node_id);
        break;
    case 0x52C7:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Vcap Overvotlage (software measurement) " << (unsigned)node_id);
        break;
    case 0x52C8:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Device overcurrent " << (unsigned)node_id);
        break;
    case 0x5301:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: CAN bus Fault " << (unsigned)node_id);
        break;
    case 0x5302:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Bootup not received " << (unsigned)node_id);
        break;
    case 0x5303:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: LPRX queue overrun " << (unsigned)node_id);
        break;
    case 0x5304:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: LPTX queue overrun " << (unsigned)node_id);
        break;
    case 0x5305:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: HPRX queue overrun " << (unsigned)node_id);
        break;
    case 0x5306:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: HPTX queue overrun " << (unsigned)node_id);
        break;
    case 0x5307:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: CAN overrun " << (unsigned)node_id);
        break;
    case 0x5308:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: CAN OFF bus " << (unsigned)node_id);
        break;
    case 0x5309:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Nodeguarding Failed " << (unsigned)node_id);
        break;
    case 0x530A:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Short PDO received " << (unsigned)node_id);
        break;
    case 0x530B:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: CANopen Heartbeat Failed " << (unsigned)node_id);
        break;
    case 0x530C:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: CANopen slave in wrong state " << (unsigned)node_id);
        break;
    case 0x530D:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: CAN ESTAT set " << (unsigned)node_id);
        break;
    case 0x530E:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SDO Handle Error " << (unsigned)node_id);
        break;
    case 0x530F:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SDO Timeout Error " << (unsigned)node_id);
        break;
    case 0x5310:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SDO Abort Error " << (unsigned)node_id);
        break;
    case 0x5311:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SDO State Error " << (unsigned)node_id);
        break;
    case 0x5312:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SDO Toggle Error " << (unsigned)node_id);
        break;
    case 0x5313:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SDO Rx Error " << (unsigned)node_id);
        break;
    case 0x5314:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SDO Length Error " << (unsigned)node_id);
        break;
    case 0x5315:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SDO Tx Error " << (unsigned)node_id);
        break;
    case 0x5316:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SDO unknown event " << (unsigned)node_id);
        break;
    case 0x5317:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SDO Bad Source " << (unsigned)node_id);
        break;
    case 0x5318:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SDO bad error number " << (unsigned)node_id);
        break;
    case 0x5319:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Motor slave in wrong state " << (unsigned)node_id);
        break;
    case 0x531A:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Ren Protocol " << (unsigned)node_id);
        break;
    case 0x5341:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Invalid DSP Protocol " << (unsigned)node_id);
        break;
    case 0x5342:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: OSC Watchdog Fault " << (unsigned)node_id);
        break;
    case 0x5343:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Fault List Overflow " << (unsigned)node_id);
        break;
    case 0x5344:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: SPI Comms Fault " << (unsigned)node_id);
        break;
    case 0x5345:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Scheduler stack overflow fault " << (unsigned)node_id);
        break;
    case 0x5346:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Internal supply out of range fault " << (unsigned)node_id);
        break;
    case 0x5381:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: CANopen anon EMCY level 4 " << (unsigned)node_id);
        break;
    case 0x5383:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Boost over voltage " << (unsigned)node_id);
        break;
    case 0x5384:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Input under voltage " << (unsigned)node_id);
        break;
    case 0x5385:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Input over voltage " << (unsigned)node_id);
        break;
    case 0x5386:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Output over voltage " << (unsigned)node_id);
        break;
    case 0x5387:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Output under Voltage " << (unsigned)node_id);
        break;
    case 0x5388:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Boost under Voltage " << (unsigned)node_id);
        break;
    case 0x5389:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Motor Over temperature " << (unsigned)node_id);
        break;
    case 0x538A:
        ROS_FATAL_STREAM("[EMCY/SEVCON]: Device under temperatrue " << (unsigned)node_id);
        break;

    // return to base (warning)
    case 0x5441:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Incompatible hardware version " << (unsigned)node_id);
        break;
    case 0x5442:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Calibration Fault " << (unsigned)node_id);
        break;
    case 0x54C1:
        ROS_WARN_STREAM("[EMCY/SEVCON]: PowerFrame Overvoltage Fault " << (unsigned)node_id);
        break;
    case 0x54C2:
        ROS_WARN_STREAM("[EMCY/SEVCON]: PowerFrame Fault " << (unsigned)node_id);
        break;
    case 0x54C3:
        ROS_WARN_STREAM("[EMCY/SEVCON]: PowerFrame s/c M1 upper " << (unsigned)node_id);
        break;
    case 0x54C4:
        ROS_WARN_STREAM("[EMCY/SEVCON]: PowerFrame s/c M1 lower " << (unsigned)node_id);
        break;
    case 0x54C5:
        ROS_WARN_STREAM("[EMCY/SEVCON]: PowerFrame s/c M2 upper " << (unsigned)node_id);
        break;
    case 0x54C6:
        ROS_WARN_STREAM("[EMCY/SEVCON]: PowerFrame s/c M2 lower " << (unsigned)node_id);
        break;
    case 0x54C7:
        ROS_WARN_STREAM("[EMCY/SEVCON]: PowerFrame s/c M3 upper " << (unsigned)node_id);
        break;
    case 0x54C8:
        ROS_WARN_STREAM("[EMCY/SEVCON]: PowerFrame s/c M3 lower " << (unsigned)node_id);
        break;
    case 0x54C9:
        ROS_WARN_STREAM("[EMCY/SEVCON]: MOSFET s/c checks incomplete " << (unsigned)node_id);
        break;
    case 0x54CA:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Pump MOSFET s/c OR IGBT M1 Low Driver Fail" << (unsigned)node_id);
        break;
    case 0x54CB:
        ROS_WARN_STREAM("[EMCY/SEVCON]: IGBT M1 High Driver Fail " << (unsigned)node_id);
        break;
    case 0x54CC:
        ROS_WARN_STREAM("[EMCY/SEVCON]: IGBT M2 Low Driver Fail " << (unsigned)node_id);
        break;
    case 0x54CD:
        ROS_WARN_STREAM("[EMCY/SEVCON]: IGBT M2 High Driver Fail " << (unsigned)node_id);
        break;
    case 0x54CE:
        ROS_WARN_STREAM("[EMCY/SEVCON]: IGBT M3 Low Driver Fail " << (unsigned)node_id);
        break;
    case 0x54CF:
        ROS_WARN_STREAM("[EMCY/SEVCON]: IGBT M3 High Driver Fail " << (unsigned)node_id);
        break;
    case 0x5741:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Invalid Powerframe Rating " << (unsigned)node_id);
        break;
    case 0x5781:
        ROS_WARN_STREAM("[EMCY/SEVCON]: CANopen anon EMCY level 5 " << (unsigned)node_id);
        break;
    case 0x5782:
        ROS_WARN_STREAM("[EMCY/SEVCON]: Boost Enable Mismatch " << (unsigned)node_id);
        break;
    default:
        break;
    }
}