#include <stdbool.h>
#include <string.h>

#include "projects/automated_warehouse/robot.h"
#include "projects/automated_warehouse/aw_message.h"
#include "projects/automated_warehouse/aw_manager.h"

#define MAX_QUEUE (MAP_HEIGHT * MAP_WIDTH)   // BFS 큐 최대 크기: 7*10=70

const int dr[4] = {-1, 1, 0, 0}; // 상하좌우
const int dc[4] = {0, 0, -1, 1};

struct Pos {
    int row, col;
};
int robot_cnt;

static bool bfs_find(int, int, int, int, int, struct Pos prev[MAP_HEIGHT][MAP_WIDTH]);

void setRobot(struct robot* _robot, const char* name, int row, int col, int required_payload, int current_payload) {
    _robot->name = name;
    _robot->row = row;
    _robot->col = col;
    _robot->required_payload = required_payload;
    _robot->current_payload = current_payload;
}

extern struct robot *robots;

// 이동 가능한 위치인지 판단하는 함수
bool is_valid(int row, int col, int required_payload) {
    if (row < 0 || row >= MAP_HEIGHT || col < 0 || col >= MAP_WIDTH)
        return false;

    char cell = map_draw_default[row][col];

    if (cell == 'X') return false;

    if (cell >= '0' && cell <= '9')
        return (cell - '0') == required_payload;

    return true;
}

// 문자 목적지를 좌표로 변환하는 함수
void get_target_position(char dest, int* dest_row, int* dest_col) {
    switch (dest) {
        case 'A': *dest_row = ROW_A; *dest_col = COL_A; break;
        case 'B': *dest_row = ROW_B; *dest_col = COL_B; break;
        case 'C': *dest_row = ROW_C; *dest_col = COL_C; break;
        case 'W': *dest_row = ROW_W; *dest_col = COL_W; break;
        case 'S': *dest_row = ROW_S; *dest_col = COL_S; break;
        default:  *dest_row = -1;    *dest_col = -1;    break;
    }
}

// BFS를 통해 가능한 경로가 있는지 확인
static bool bfs_find(int sr, int sc, int tr, int tc, int required, struct Pos prev[MAP_HEIGHT][MAP_WIDTH])
{
    static struct Pos q[MAX_QUEUE];
    bool visited[MAP_HEIGHT][MAP_WIDTH] = { false };
    int f = 0, r = 0;

    // 시작점 설정
    for (int i = 0; i < MAP_HEIGHT; i++)
        for (int j = 0; j < MAP_WIDTH; j++)
            prev[i][j] = (struct Pos){ -1, -1 };

    visited[sr][sc] = true;
    q[r++] = (struct Pos){ sr, sc };

    // BFS 반복
    while (f < r) {
        struct Pos cur = q[f++];
        // 목표 도달 시 true 반환
        if (cur.row == tr && cur.col == tc)
            return true;

            // 네 방향 탐색
        for (int d = 0; d < 4; d++) {
            int nr = cur.row + dr[d];
            int nc = cur.col + dc[d];
            if (is_valid(nr, nc, required) && !visited[nr][nc]) {
                visited[nr][nc] = true;
                prev[nr][nc] = cur;
                if (r < MAX_QUEUE)
                    q[r++] = (struct Pos){ nr, nc };
            }
        }
    }
    return false; // 경로 없음
}

// 로봇의 현재 위치에서 현재 목표까지 한 칸 이동 좌표를 메세지로 설정하는 함수
void calculate_path(struct robot *robot, struct message *msg, char target_char) {
    int sr = robot->row;
    int sc = robot->col;
    int cp_row = -1, cp_col = -1;
    int tr, tc;
    char checkpoint = robot->required_payload + '0';

    // 적재 장소 도착 시 payload 획독
    if (robot->current_payload == 0 &&
        map_draw_default[sr][sc] == checkpoint) {
        robot->current_payload = robot->required_payload;
        robot->required_payload = -1;
        robot->checkpoint_done = true;
    }

    // 맵 전체에서 적재 장소 좌표 탐색
    for (int r = 0; r < MAP_HEIGHT; r++)
        for (int c = 0; c < MAP_WIDTH; c++)
            if (map_draw_default[r][c] == checkpoint) {
                cp_row = r;
                cp_col = c;
            }

    // 목표 장소 좌표 변환
    get_target_position(target_char, &tr, &tc);
    // 이미 목적지에 도착한 경우 이동 생략
    if (robot->checkpoint_done && robot->row == tr && robot->col == tc) {
        msg->row = robot->row;
        msg->col = robot->col;
        msg->required_payload = robot->required_payload;
        return;
    }
    
    struct Pos prev[MAP_HEIGHT][MAP_WIDTH];
    for (int i = 0; i < MAP_HEIGHT; i++)
        for (int j = 0; j < MAP_WIDTH; j++)
            prev[i][j] = (struct Pos){ -1, -1 };

    // payload 전
    if (robot->required_payload == -1) {
        if (!bfs_find(sr, sc, tr, tc, -1, prev)) {
            msg->row = msg->col = MSG_INVALID;
            return;
        }
        // 시작 바로 다음 칸 설정
        struct Pos cur = { tr, tc };
        if (prev[cur.row][cur.col].row == -1) {
            msg->row = msg->col = MSG_INVALID;
            return;
        }
        while (!(prev[cur.row][cur.col].row == sr && prev[cur.row][cur.col].col == sc)) {
            cur = prev[cur.row][cur.col];
        }
        msg->row = cur.row;
        msg->col = cur.col;
        msg->required_payload = robot->required_payload;
        return;
    }

    // 적재 장소 좌표 미발견 시 invalid
    if (cp_row == -1) {
        msg->row = msg->col = MSG_INVALID;
        return;
    }

    // payload 획득 전 적재 장소 이동 로직
    if (robot->current_payload == 0 && map_draw_default[sr][sc] != checkpoint) {
        if (!bfs_find(sr, sc, cp_row, cp_col, robot->required_payload, prev)) {
            msg->row = msg->col = MSG_INVALID;
            return;
        }
        struct Pos cur = { cp_row, cp_col };
        if (prev[cur.row][cur.col].row == -1) {
            msg->row = msg->col = MSG_INVALID;
            return;
        }
        while (!(prev[cur.row][cur.col].row == sr && prev[cur.row][cur.col].col == sc)) {
            cur = prev[cur.row][cur.col];
        }
        msg->row = cur.row;
        msg->col = cur.col;
        msg->required_payload = robot->required_payload;
        return;
    }

    // 적재 장소 방문 이후 목표 이동 BFS
    if (!bfs_find(sr, sc, tr, tc, -1, prev)) {
        msg->row = msg->col = MSG_INVALID;
        return;
    }
    struct Pos cur = { tr, tc };
    if (prev[cur.row][cur.col].row == -1) {
        msg->row = msg->col = MSG_INVALID;
        return;
    }
    // 첫 번째 이동 칸 역추적
    while (!(prev[cur.row][cur.col].row == sr && prev[cur.row][cur.col].col == sc)) {
        cur = prev[cur.row][cur.col];
    }
    int next_r = cur.row;
    int next_c = cur.col;

    // 인접하지 않는 경우 정지
    if (abs(next_r - sr) + abs(next_c - sc) != 1) {
        next_r = sr;
        next_c = sc;
    }

    msg->row = next_r;
    msg->col = next_c;
    msg->required_payload = robot->required_payload;
}

// 해당 좌표가 목적지인지 확인하는 함수
bool is_dest_cell(int row, int col) {
    return (row==ROW_A && col==COL_A) ||
           (row==ROW_B && col==COL_B) ||
           (row==ROW_C && col==COL_C);   
}

// 주어진 좌표에 다른 로봇이 점유 중인지 확인하는 함수(목적지에 도착 완료한 로봇은 무시)
bool is_robot_on(int row, int col) {
    for (int i = 0; i < robot_cnt; ++i) {
        if (robots[i].row == row && robots[i].col == col) {
            if (robots[i].checkpoint_done && is_dest_cell(row, col))
                continue;
            return true;
        }
    }
    return false;
}

// 다음 목표 위치를 기준으로 충돌 여부 판단하는 함수
bool is_future_position_conflict(int r, int c, int self_idx, struct message *s_msg)
{
    for (int i = 0; i < robot_cnt; ++i) {
        if (i == self_idx) continue;
        if (s_msg[i].row == r && s_msg[i].col == c) {
            if (robots[i].checkpoint_done && is_dest_cell(r, c))
                continue;
            return true;
        }
    }
    return false;
}

// 충돌 시 우선순위 낮은 로봇이 주변으로 후퇴할 수 있는 경로 탐색하는 함수
bool find_retreat_path(int sr, int sc, int required_payload,
    int *rr, int *rc,
    int self_idx, struct message *s_msg)
{
    static const int dr[4] = { -1, 1, 0, 0 };
    static const int dc[4] = {  0, 0, -1, 1 };
    struct Pos prev[MAP_HEIGHT][MAP_WIDTH];
    bool visited[MAP_HEIGHT][MAP_WIDTH] = { false };
    struct Pos q[MAP_HEIGHT * MAP_WIDTH];
    int f = 0, r = 0;

    int tr, tc;
    get_target_position(final_dest[self_idx], &tr, &tc);

    // 인접한 1칸 후퇴 시도 
    for (int d = 0; d < 4; ++d) {
        int nr = sr + dr[d], nc = sc + dc[d];
        if (nr<0||nr>=MAP_HEIGHT||nc<0||nc>=MAP_WIDTH) continue;
        if (map_draw_default[nr][nc] == 'X') continue;
        if (is_robot_on(nr, nc)) continue;
        if (is_future_position_conflict(nr, nc, self_idx, s_msg)) continue;
        if (is_dest_cell(nr,nc) && (nr!=tr || nc!=tc)) continue;
        *rr = nr; *rc = nc;
        return true;
    }

    for (int i = 0; i < MAP_HEIGHT; i++)
      for (int j = 0; j < MAP_WIDTH; j++)
        prev[i][j] = (struct Pos){ -1, -1 };

    visited[sr][sc] = true;
    q[r++] = (struct Pos){ sr, sc };

    // 1) 목적지 제약 BFS 탐색
    while (f < r) {
        struct Pos cur = q[f++];
        for (int d = 0; d < 4; d++) {
            int nr = cur.row + dr[d];
            int nc = cur.col + dc[d];
            if (nr<0||nr>=MAP_HEIGHT||nc<0||nc>=MAP_WIDTH) continue;
            if (visited[nr][nc]) continue;
            if (!is_valid(nr,nc,required_payload)) continue;
            if (is_robot_on(nr,nc)) continue;
            if (is_future_position_conflict(nr,nc,self_idx,s_msg)) continue;
            if (is_dest_cell(nr,nc) && (nr!=tr || nc!=tc)) continue;

            visited[nr][nc] = true;
            prev[nr][nc] = cur;
            q[r++] = (struct Pos){ nr, nc };

            struct Pos back = { nr, nc };
            while (!(prev[back.row][back.col].row == sr &&
                     prev[back.row][back.col].col == sc)) {
                back = prev[back.row][back.col];
            }
            *rr = back.row;
            *rc = back.col;
            return true;
        }
    }

    // 3) 목적지 제약 제거 후퇴 경로 탐색
    f = r = 0;
    memset(visited, 0, sizeof(visited));
    for (int i = 0; i < MAP_HEIGHT; i++)
      for (int j = 0; j < MAP_WIDTH; j++)
        prev[i][j] = (struct Pos){ -1, -1 };

    visited[sr][sc] = true;
    q[r++] = (struct Pos){ sr, sc };

    while (f < r) {
        struct Pos cur = q[f++];
        for (int d = 0; d < 4; d++) {
            int nr = cur.row + dr[d];
            int nc = cur.col + dc[d];
            if (nr<0||nr>=MAP_HEIGHT||nc<0||nc>=MAP_WIDTH) continue;
            if (visited[nr][nc]) continue;
            if (!is_valid(nr,nc,required_payload)) continue;
            if (is_robot_on(nr,nc)) continue;
            if (is_future_position_conflict(nr,nc,self_idx,s_msg)) continue;

            visited[nr][nc] = true;
            prev[nr][nc] = cur;
            q[r++] = (struct Pos){ nr, nc };

            struct Pos back = { nr, nc };
            while (!(prev[back.row][back.col].row == sr &&
                     prev[back.row][back.col].col == sc)) {
                back = prev[back.row][back.col];
            }
            *rr = back.row;
            *rc = back.col;
            return true;
        }
    }

    // 후퇴 경로 없음
    return false;
}

