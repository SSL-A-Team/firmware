use ateam_common_packets::bindings::ParameterCommand;
use ateam_common_packets::bindings::ParameterName;

pub trait ParameterInterface {
    fn processes_cmd(&self, param_cmd: &ParameterCommand) -> bool;

    fn has_name(&self, param_name: ParameterName::Type) -> bool;

    fn apply_command(
        &mut self,
        param_cmd: &ParameterCommand,
    ) -> Result<ParameterCommand, ParameterCommand>;
}

impl ParameterInterface for ateam_robot_motion::RobotMotion {
    fn processes_cmd(&self, param_cmd: &ParameterCommand) -> bool {
        self.has_name(param_cmd.parameter_name)
    }

    fn has_name(&self, param_name: ParameterName::Type) -> bool {
        self.has_parameter(param_name)
    }

    fn apply_command(
        &mut self,
        param_cmd: &ParameterCommand,
    ) -> Result<ParameterCommand, ParameterCommand> {
        self.apply_parameter(param_cmd)
    }
}
