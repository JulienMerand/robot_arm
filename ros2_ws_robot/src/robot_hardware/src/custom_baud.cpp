// Set any baud rate (e.g. 250000) with the Linux termios2 interface.
// In its own file: <asm/termbits.h> conflicts with <termios.h>.
#include <asm/termbits.h>
#include <sys/ioctl.h>

namespace robot_hardware
{

bool set_custom_baud(int fd, int baud_rate)
{
  struct termios2 tio;
  if (ioctl(fd, TCGETS2, &tio) != 0) {return false;}
  tio.c_cflag &= ~CBAUD;
  tio.c_cflag |= BOTHER;
  tio.c_ispeed = static_cast<speed_t>(baud_rate);
  tio.c_ospeed = static_cast<speed_t>(baud_rate);
  return ioctl(fd, TCSETS2, &tio) == 0;
}

}  // namespace robot_hardware
