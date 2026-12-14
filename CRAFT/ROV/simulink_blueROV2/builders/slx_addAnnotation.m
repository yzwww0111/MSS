function h = slx_addAnnotation(parentPath, textStr, pos, bgColor)
% slx_addAnnotation  Add a clean formula or usage annotation inside a
% Simulink model or subsystem (compatible with MATLAB R2026a).
%
% Inputs:
%   parentPath : Full Simulink path of the model or subsystem
%   textStr    : Multi-line string/char with formulas or usage notes
%   pos        : [x y] top-left coordinates (default [20 -90])
%   bgColor    : Background color (default 'white')

if nargin < 3 || isempty(pos)
    pos = [20 -90];
end
if nargin < 4 || isempty(bgColor)
    bgColor = 'white';
end

h = Simulink.Annotation(parentPath, textStr);
h.Position = pos;
h.HorizontalAlignment = 'left';
h.VerticalAlignment = 'top';
h.FontSize = 10;
h.BackgroundColor = bgColor;
h.DropShadow = 'off';
h.Interpreter = 'off';
end
