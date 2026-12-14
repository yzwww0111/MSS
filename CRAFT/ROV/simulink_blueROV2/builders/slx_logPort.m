function slx_logPort(blockPath, portIdx, sigName)
% slx_logPort  Enable Simulink Signal Logging (logsout) on a block's output
% port with a clean custom signal name.
%
% Inputs:
%   blockPath : Full Simulink path of the source block (e.g. 'Model/Guidance')
%   portIdx   : 1-based output port index
%   sigName   : Logged signal name in logsout

ph = get_param(blockPath, 'PortHandles');
outPort = ph.Outport(portIdx);
set_param(outPort, ...
    'DataLogging', 'on', ...
    'DataLoggingNameMode', 'Custom', ...
    'DataLoggingName', sigName);
end
