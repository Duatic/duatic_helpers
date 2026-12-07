cmake_minimum_required(VERSION 3.22)
project(duatic_robot_logging NONE)

# Relative to the /usr prefix, where systemd reads vendor configuration.
install(FILES systemd/zz-duatic.conf DESTINATION lib/systemd/journald.conf.d)
install(FILES tmpfiles/duatic-logging.conf DESTINATION lib/tmpfiles.d)
# Inert until atop is installed.
install(FILES atop/zz-duatic.conf DESTINATION lib/systemd/system/atop.service.d)
install(FILES atop/atop.env DESTINATION share/duatic_robot_logging)
