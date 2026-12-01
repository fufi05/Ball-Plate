function measured_m = ball_plate_camera_sample(time_s,position_m,current_time_s,delay_s,camera)
% Delayed, noisy and quantized camera-equivalent measurement in metres.
if isempty(time_s) || size(position_m,2)~=numel(time_s) || ...
        size(position_m,1)~=2 || any(~isfinite(time_s(:))) || ...
        any(~isfinite(position_m(:))) || ~isscalar(current_time_s) || ...
        ~isfinite(current_time_s) || ~isscalar(delay_s) || ...
        ~isfinite(delay_s) || delay_s<0 || any(diff(time_s(:))<=0) || ...
        current_time_s<time_s(1) || current_time_s>time_s(end)
    error('Historial de posición/tiempo o retardo de cámara inválido.');
end
if ~isfinite(camera.noise_std_m) || camera.noise_std_m<0 || ...
        ~isfinite(camera.quantization_m) || camera.quantization_m<0
    error('Ruido y cuantización de cámara deben ser finitos y no negativos.');
end
capture_time=max(time_s(1),current_time_s-delay_s);
if numel(time_s)==1
    captured=position_m(:,1);
else
    captured=interp1(time_s(:),position_m.',capture_time,'linear').';
end
measured_m=captured+camera.noise_std_m*randn(2,1);
if camera.quantization_m>0
    measured_m=camera.quantization_m* ...
        round(measured_m/camera.quantization_m);
end
end
