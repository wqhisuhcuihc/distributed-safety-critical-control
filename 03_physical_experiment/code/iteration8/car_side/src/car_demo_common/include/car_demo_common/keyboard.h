// ============================================================================
// keyboard.h — 原始键盘读取类
//
// 原样搬自 ROS1 多份同名文件(controller/src/keyboard.h、cars/src/keyboard.h
// 等,内容一致),仅做无 ROS 化改造:ROS_INFO 改为 printf。
// termios 原生模式,键值约定必须与硬件终端匹配:
//   方向键: UP=65 DOWN=66 RIGHT=67 LEFT=68(27 91 开头被忽略,原版如此)
//   数字小键盘 + / -: 43 / 45;ENTER=10(LF);BACKSPACE=127(DEL)
// 注意:个别终端回车发 CR(13),原版静默忽略 —— 保留 SHOW_KEY_VALUE 便于诊断。
// ============================================================================
#ifndef CAR_DEMO_KEYBOARD_H_
#define CAR_DEMO_KEYBOARD_H_

#include <termios.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

/*更换键盘务必先查看键值是否正确*/
//#define SHOW_KEY_VALUE

#define SPACEBAR 32
#define COMMA  44
#define DOT    46
#define UP     65    //27 91 65 箭头有三个键值,在这里取最后一个,但是27(ESC) 91 不能再使用
#define DOWN   66
#define RIGHT  67
#define LEFT   68
#define PLUS   43    //数字键盘+
#define MINUS  45    //数字键盘-
#define ENTER  10
#define BACKSPACE    127
#define R      114

class KB
{
public:
  bool isOK = false;

  /* 摘自 ROS turtle_teleop_key 的原始键盘事件读取 */
  char Event()
  {
    char c;

    // get the console in raw mode
    tcgetattr(m_kfd, &m_cooked);
    memcpy(&m_raw, &m_cooked, sizeof(struct termios));
    m_raw.c_lflag &= ~(ICANON | ECHO);
    // Setting a new line, then end of file
    m_raw.c_cc[VEOL] = 1;
    m_raw.c_cc[VEOF] = 2;
    tcsetattr(m_kfd, TCSANOW, &m_raw);

    // get the next event from the keyboard
    if (read(m_kfd, &c, 1) < 0)
    {
      perror("read():");
      exit(-1);
    }

#ifdef SHOW_KEY_VALUE
    /*打印键值*/
    printf("%d\n", c);
    printf("0x%02X\n", c);
#endif

    switch (c)          //修改这里调用即可
    {
      case UP        : m_command = UP;        isOK = true; break;
      case DOWN      : m_command = DOWN;      isOK = true; break;
      case LEFT      : m_command = LEFT;      isOK = true; break;
      case RIGHT     : m_command = RIGHT;     isOK = true; break;
      case PLUS      : m_command = PLUS;      isOK = true; break;
      case MINUS     : m_command = MINUS;     isOK = true; break;
      case DOT       : m_command = DOT;       isOK = true; break;
      case COMMA     : m_command = COMMA;     isOK = true; break;
      case R         : printf("Reset!\n");    m_command = R;       isOK = true; break;
      case ENTER     : printf("Take off!\n"); m_command = ENTER;   isOK = true; break;
      case BACKSPACE : printf("Land!\n");     m_command = BACKSPACE; isOK = true; break;
      case SPACEBAR  : printf("Release!\n");  m_command = SPACEBAR; isOK = true; break;
    }
    return m_command;
  }

private:
  int m_kfd = 0;
  char m_command = '0';
  struct termios m_cooked, m_raw;
};

#endif  // CAR_DEMO_KEYBOARD_H_
