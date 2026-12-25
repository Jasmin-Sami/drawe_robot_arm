function send(sp, v)
    writeline(sp, sprintf('%.1f,%.1f,%.1f,%.1f,%.1f', v));
    while true
        r = readline(sp);
        if isempty(r) || ismissing(r)
            error('No reply from Arduino. Check USB, power and I2C wiring.');
        end
        r = strtrim(r);
        if r == "K", return; end
        if r == "ERR", error('Arduino rejected the command.'); end
        disp(r);
    end
end