#include "RDC_SystemTasks.hpp"

void initializeAllSystems()
{

    DriverlessSystemInstance::create(
        etl::delegate<void(bool, uint8_t)>::create<FDCInterface, &FDCInterface::setFDCControl>(FDCInterfaceInstance::instance()),
        etl::delegate<DriverlessMission_e()>::create<FDCInterface, &FDCInterface::getDriverlessMision>(FDCInterfaceInstance::instance()),
        etl::delegate<EBSData_s()>::create<FDCInterface, &FDCInterface::getEbsData>(FDCInterfaceInstance::instance()),
        etl::delegate<bool()>::create<FDCInterface, &FDCInterface::getEbsSupervisorStatus>(FDCInterfaceInstance::instance()),
        etl::delegate<unsigned long()>::create<sys_time::hal_millis>(),
        etl::delegate<BrakeFluidPressureData_s()>::create<FDCInterface, &FDCInterface::getBrakeData>(FDCInterfaceInstance::instance()));

    DriverlessStateMachineInstance::create(
        etl::delegate<bool()>::create<ADCInterface, &ADCInterface::getDsmsActiveExt>(ADCInterfaceInstance::instance()),
        etl::delegate<VehicleState_e()>::create<DrivebrainInterface, &DrivebrainInterface::getVehicleState>(DrivebrainInterfaceInstance::instance()),
        etl::delegate<bool()>::create<DriverlessSystem, &DriverlessSystem::startupCheckNoTS>(DriverlessSystemInstance::instance()),
        etl::delegate<bool()>::create<DriverlessSystem, &DriverlessSystem::startupCheckTSActive>(DriverlessSystemInstance::instance()),
        etl::delegate<bool()>::create<FDCInterface, &FDCInterface::getEbsPressureOk>(FDCInterfaceInstance::instance()),
        etl::delegate<void()>::create<DriverlessSystem, &DriverlessSystem::resetNoTSValues>(DriverlessSystemInstance::instance()),
        etl::delegate<void()>::create<DriverlessSystem, &DriverlessSystem::resetTSActiveValues>(DriverlessSystemInstance::instance()));
}

HT_TASK::TaskResponse runTickStateMachine(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    DriverlessStateMachineInstance::instance().tickStateMachine(sys_time::hal_millis());
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse initWatchdog(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    WatchdogInstance::create(RDCSystems::WATCHDOG_TIMEOUT_MS);
    pinMode(PinAssignments::WATCHDOG_IN_PIN, OUTPUT);
    pinMode(PinAssignments::DS_SENSORS_OK_PIN, OUTPUT);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse runKickWatchdog(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    digitalWrite(PinAssignments::WATCHDOG_IN_PIN, WatchdogInstance::instance().getRDCWatchdogState(sys_time::hal_millis()));
    digitalWrite(
        PinAssignments::DS_SENSORS_OK_PIN,
        true); // TODO: implement a function instead of true that validates the ds sensors are ok and sets the ds_sensors_ok pin to that.
    return HT_TASK::TaskResponse::YIELD;
}
