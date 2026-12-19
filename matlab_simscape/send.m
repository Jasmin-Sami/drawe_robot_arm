function send(sp, v)
    writeline(sp, sprintf('%.1f,%.1f,%.1f,%.1f,%.1f', v));
    readline(sp);                 % waits for the Arduino's "K"
end