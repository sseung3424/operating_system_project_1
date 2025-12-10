#include <stdio.h>
#include <string.h>
#include <stdlib.h> 

#include "threads/init.h"
#include "threads/malloc.h"
#include "threads/synch.h"
#include "threads/thread.h"

#include "devices/timer.h"
#include "devices/shutdown.h"

#include "projects/automated_warehouse/automated_warehouse.h"
#include "projects/automated_warehouse/aw_manager.h"
#include "projects/automated_warehouse/aw_message.h"
#include "projects/automated_warehouse/robot.h"

#define STEP_DELAY 100 // 로봇 이동 시 딜레이

struct robot* robots;
struct message_box* boxes_from_central_control_node;
struct message_box* boxes_from_robots;
struct semaphore** path_sema;
char *final_dest;
char *dest;
extern int robot_cnt;

/*
 * 중앙 관제 노드 스레드 함수
 * 1) 로봇 상태 출력
 * 2) 각 로봇의 다음 경로 계산
 * 3) 충돌 감지 및 우선순위 결정 
 * 4) 후퇴 경로 처리(데드락 회피 전략)
 * 5) 로봇 이동 메세지 전송 및 상태 메세지 수신
 * 6) 종료 조건 확인 
 */
void run_cnt(void* args_void) {
    struct cnt_args* args = (struct cnt_args*)args_void;
    int r_num = args->r_num; // 로봇 수
    char* dest = args->dest; // 하역 장소
    int swap_cooldown[r_num]; // 후퇴 쿨타임
    memset(swap_cooldown, 0, sizeof(swap_cooldown));

    // 메시지 박스 초기화 (dirtyBit = 0)
    for (int i = 0; i < r_num; ++i) {
        boxes_from_central_control_node[i].dirtyBit = 0; 
        boxes_from_robots[i].dirtyBit = 0;  
    }

    // 송수신 메세지 
    struct message* s_msg = malloc(sizeof(struct message) * r_num);
    struct message r_msg[r_num];

    while (1) {
        // 1) 로봇 상태 출력
        print_map(robots, r_num);

        // 2) 각 로봇의 다음 경로 계산
        for (int i = 0; i < r_num; i++) {
            int tr, tc;
            // 하역 장소 좌표로 변환
            get_target_position(dest[i], &tr, &tc);
        
            // 이미 적재 장소에 들렀고 하역 장소에 도착했다면 현재 위치 유지 
            if (robots[i].checkpoint_done && robots[i].row == tr && robots[i].col == tc) {
                // 이미 도착한 로봇: 경로 계산 안 함
                s_msg[i].row = robots[i].row;
                s_msg[i].col = robots[i].col;
                continue;
            }
            // 후퇴 쿨타임에 있는 로봇이면 쿨타임만 감소시킴 
            if (swap_cooldown[i] > 0) {
                swap_cooldown[i]--;
                s_msg[i].row = MSG_INVALID;
                s_msg[i].col = MSG_INVALID;
                continue;
            }
            // BFS를 이용해 실제 경로 계산 
            calculate_path(&robots[i], &s_msg[i], dest[i]);
        }

        // 3) 충돌 감지 및 우선순위 결정 
        bool swapped[r_num];
        memset(swapped, 0, sizeof(swapped));
        for (int i = 0; i < r_num; i++) {
            for (int j = i + 1; j < r_num; j++) {

                // 이미 적재 장소에 들렀고 목적지에 도착한 로봇과의 충돌은 무시 
                if ((robots[i].checkpoint_done && is_dest_cell(robots[i].row, robots[i].col)
                    && s_msg[j].row == robots[i].row && s_msg[j].col == robots[i].col)
                ||(robots[j].checkpoint_done && is_dest_cell(robots[j].row, robots[j].col)
                    && s_msg[i].row == robots[j].row && s_msg[i].col == robots[j].col)){
                    continue;
                }

                // 후퇴 쿨타임에 있는 로봇은 충돌 감지에서 제외 
                if (swap_cooldown[i] > 0 || swap_cooldown[j] > 0)
                continue;

                // 충돌 유형 판단 
                bool head_on = // 1. 두 로봇의 다음 경로가 같을 때 (정면 충돌)
                    (s_msg[i].row == s_msg[j].row &&
                    s_msg[i].col == s_msg[j].col);

                bool crossing = // 2. 두 로봇이 다음 경로가 서로의 현재 위치일 때 
                    s_msg[i].row == robots[j].row && s_msg[i].col == robots[j].col &&
                    s_msg[j].row == robots[i].row && s_msg[j].col == robots[i].col;

                int d_now  = abs(robots[i].row - robots[j].row)
                        + abs(robots[i].col - robots[j].col);
                int d_next = abs(s_msg[i].row - s_msg[j].row)
                        + abs(s_msg[i].col - s_msg[j].col);
                bool tailgate =  // 3. 두 로봇이 인접해있고 다음 경로가 같을 때 (후면 충돌)
                    (d_now == 1 && d_next == 0);

                // 충돌 발생하지 않았다면 넘어감 
                if (!(head_on || crossing || tailgate)) continue;

                // 충돌 발생했다면 적재 장소 통과 여부 또는 인덱스에 따라 양보 결정 
                if (head_on || crossing || tailgate) {
                    bool i_done = robots[i].checkpoint_done;
                    bool j_done = robots[j].checkpoint_done;
                
                    int low = (i_done ^ j_done) ? (i_done ? j : i) : ((i < j) ? j : i);
                    swapped[low] = true; // 적재 장소 통과했거나 인덱스 낮은 쪽이 우선순위 높음
                }

                /* ---------- 우선순위 ---------- */
                bool i_done = robots[i].checkpoint_done;
                bool j_done = robots[j].checkpoint_done;

                int low;           /* 양보할 로봇 인덱스 */
                if (i_done ^ j_done) {           /* 숫자칸 통과 ↓ 우선 */
                    low = i_done ? j : i;
                } else {                          /* 둘 다 같으면 인덱스 큰 쪽 양보 */
                    low = (i < j) ? j : i;
                }
                swapped[low] = true;
            }
        }

        // 4) 후퇴 경로 처리 
        for (int i = 0; i < r_num; i++) {
            if (swapped[i]) { // 후퇴 처리 필요 
                int retreat_r, retreat_c;
                bool found = find_retreat_path( // 후퇴 경로 계산 
                    robots[i].row, robots[i].col,
                    robots[i].required_payload,
                    &retreat_r, &retreat_c, i, s_msg);
                if (found) { // 후퇴 경로 있을 경우 
                    s_msg[i].row = retreat_r;
                    s_msg[i].col = retreat_c;
                    swap_cooldown[i] = 2; // 후퇴 후 쿨타임 설정 
                } else { // 후퇴 경로 없을 경우 
                    s_msg[i].row = MSG_INVALID;
                    s_msg[i].col = MSG_INVALID;
                }
            }
        }
        
        // 5) 로봇 이동 메세지 전송 및 상태 메세지 수신
        for (int i = 0; i < r_num; i++) {
            // 유효하지 않은 메시지이면 무시
            if (s_msg[i].row == MSG_INVALID) continue;

            // 로봇이 이동해야 하고 아직 메시지를 보내지 않았다면
            if ((s_msg[i].row != robots[i].row || s_msg[i].col != robots[i].col) &&
                boxes_from_central_control_node[i].dirtyBit == 0) {
                send_message(&boxes_from_central_control_node[i], &s_msg[i]);
            }

            // 로봇으로부터 메시지 수신
            if (boxes_from_robots[i].dirtyBit == 1) {
                r_msg[i] = receive_message(&boxes_from_robots[i]);
                // 로봇 스레드 깨우기
                unblock_threads();
            }
        }

        increase_step();

         /* === 종료 판정 === */
         bool all_arrived = true;
         for (int i = 0; i < r_num; ++i) {
             int tr, tc;
             get_target_position(final_dest[i], &tr, &tc);   // 원본 목적지
 
        bool arrived =
            robots[i].checkpoint_done &&        // 숫자칸 통과했고
            robots[i].row == tr && robots[i].col == tc;   // 정확히 목적지

        if (!arrived) { all_arrived = false; break; }
         }
 
         if (all_arrived) {
             printf("All robots arrived at destinations.\n");
             shutdown_power_off();
         }
    }
}

/*
 * 로봇 스레드 함수
 * 1) 종료 조건 확인
 * 2) 중앙 관제 노드로부터 이동 명령 수신
 * 3) 경로 락 획득 (필요시)
 * 4) 로봇 위치 갱신 및 payload 처리
 * 5) 이동 결과 보고 및 대기
 */
void run_thread(void* index) {
    int idx = *(int*)index; // 로봇 인덱스
    struct message s_msg;
    struct message r_msg;

    while (1) {
        // 1) 종료 조건 확인 (적재 장소 및 하역 장소 도착)
        int tr, tc;
        get_target_position(final_dest[idx], &tr, &tc);
        if (robots[idx].checkpoint_done &&
            robots[idx].row == tr && robots[idx].col == tc) {
            thread_exit();  // 도착 완료, 스레드 종료
        }

        // 2) 중앙 관제 노드로부터 이동 명령 수신
        r_msg = receive_message(&boxes_from_central_control_node[idx]);

        // 이동 명령이 양보 (MSG_INVALID)인 경우
        if (r_msg.row == MSG_INVALID) {
            s_msg.row              = robots[idx].row;
            s_msg.col              = robots[idx].col;
            s_msg.current_payload  = robots[idx].current_payload;
            s_msg.required_payload = robots[idx].required_payload;
            if (boxes_from_robots[idx].dirtyBit == 0)
                send_message(&boxes_from_robots[idx], &s_msg);
            thread_yield();
            continue;
        }

        // 제자리 이동 명령일 경우 보고만 하고 대기
        if (r_msg.row == robots[idx].row && r_msg.col == robots[idx].col) {
            s_msg.row = robots[idx].row;
            s_msg.col = robots[idx].col;
            s_msg.current_payload = robots[idx].current_payload;
            s_msg.required_payload = robots[idx].required_payload;

            if (boxes_from_robots[idx].dirtyBit == 0)
                send_message(&boxes_from_robots[idx], &s_msg);

            // 다음 명령까지 대기
            block_thread();
            continue;
        }

        // 이전 위치 저장
        int prev_row = robots[idx].row;
        int prev_col = robots[idx].col;

        // 3) 경로 락 획득 (목적지 좌표는 예외)
        static const int dest_row[] = {ROW_A, ROW_B, ROW_C, ROW_W};
        static const int dest_col[] = {COL_A, COL_B, COL_C, COL_W};
        const int NUM_DEST = 4;

        bool need_lock = true;
        for (int k = 0; k < NUM_DEST; k++)
            if (r_msg.row == dest_row[k] && r_msg.col == dest_col[k]) {
                need_lock = false;
                break;
            }

        if (need_lock) {
            if (!sema_try_down(&path_sema[r_msg.row][r_msg.col])) {
                // 락 획득 실패 시 현재 위치 보고 후 양보
                struct message s_msg;
                s_msg.row              = robots[idx].row;
                s_msg.col              = robots[idx].col;
                s_msg.current_payload  = robots[idx].current_payload;
                s_msg.required_payload = robots[idx].required_payload;
                send_message(&boxes_from_robots[idx], &s_msg);
                thread_yield();
                continue;  
            }
        }

        if (r_msg.row == MSG_INVALID) {
            // 다시 양보가 필요한 경우
            s_msg.row              = robots[idx].row;
            s_msg.col              = robots[idx].col;
            s_msg.current_payload  = robots[idx].current_payload;
            s_msg.required_payload = robots[idx].required_payload;
            if (boxes_from_robots[idx].dirtyBit == 0)
                send_message(&boxes_from_robots[idx], &s_msg);
            thread_yield();
            continue;
        }

        // 4) 위치 갱신
        int old_row = robots[idx].row;
        int old_col = robots[idx].col;
        robots[idx].row = r_msg.row;
        robots[idx].col = r_msg.col;

        // 숫자칸 도착 시 payload 확인 및 적재
        char cell = map_draw_default[robots[idx].row][robots[idx].col];

        if ('0' <= cell && cell <= '9') {
                int payload_on_cell = cell - '0';
                if (robots[idx].required_payload == payload_on_cell) {
                    robots[idx].current_payload  = payload_on_cell;
                    robots[idx].required_payload = -1;
                    robots[idx].checkpoint_done  = true;  
                }
        }


        // 이동 딜레이
        thread_sleep(STEP_DELAY);

        // 지나온 칸 lock 해제 (목적지 제외)
        bool old_need_unlock = true;
        for (int k = 0; k < NUM_DEST; k++)
            if (old_row == dest_row[k] && old_col == dest_col[k]) {
                old_need_unlock = false;
                break;
            }

        if (old_need_unlock)
            sema_up(&path_sema[old_row][old_col]);

        // 5) 이동 결과 보고
        s_msg.row = robots[idx].row;
        s_msg.col = robots[idx].col;
        s_msg.current_payload = robots[idx].current_payload;
        s_msg.required_payload = robots[idx].required_payload;

        if (s_msg.row == MSG_INVALID) {
            s_msg.row = robots[idx].row;
            s_msg.col = robots[idx].col;
        }
        send_message(&boxes_from_central_control_node[idx], &s_msg);

        if (boxes_from_robots[idx].dirtyBit == 0) {
            send_message(&boxes_from_robots[idx], &s_msg);
            block_thread();
        }
    }
}

/*
 * 시뮬레이터 진입점 
 * 1) 파라미터 파싱 
 * 2) 전역 구조체 및 세마포어 초기화 
 * 3) 중앙 관제 노드 및 로봇 스레드 생성 
 */  
void run_automated_warehouse(char **argv) {
    init_automated_warehouse(argv);

    printf("implement automated warehouse!\n");

    // 1) 파라미터 파싱
    int r_num = atoi(argv[1]);
    char* r_descript = argv[2];
    robot_cnt = r_num;

    int j = 0, n = 0;
    int payload[r_num];
    dest = malloc(sizeof(char) * r_num);

    while (r_descript[j]) {
        if (r_descript[j] == ':') { j++; continue; }
        payload[n] = r_descript[j] - '0';
        j++;
        dest[n] = r_descript[j];
        j++;
        n++;
    }

    if (n != r_num) {
        printf("Error: 로봇 수 불일치: 기대 %d개, 입력 %d개\n", r_num, n);
        thread_exit();
    }

    final_dest = malloc(sizeof(char) * r_num);
    memcpy(final_dest, dest, r_num);

    // 로봇 구조체 초기화
    robots = malloc(sizeof(struct robot) * r_num);
    for (int i = 0; i < r_num; i++) {
        char name[4];
        snprintf(name, sizeof(name), "R%d", i + 1);
        char* name_cpy = malloc(strlen(name) + 1);
        strlcpy(name_cpy, name, strlen(name) + 1);
        setRobot(&robots[i], name_cpy, ROW_W, COL_W, payload[i], 0);
    }

    // 메시지 박스 초기화
    boxes_from_central_control_node = malloc(sizeof(struct message_box) * r_num);
    boxes_from_robots = malloc(sizeof(struct message_box) * r_num);
    list_init(&blocked_threads);
    for (int i = 0; i < r_num; ++i) {
        boxes_from_central_control_node[i].dirtyBit = 0;
        boxes_from_robots[i].dirtyBit = 0;
    }

    // 경로 세마포어 초기화 
    path_sema = malloc(sizeof(struct semaphore*) * MAP_HEIGHT);
    for (int i = 0; i < MAP_HEIGHT; i++) {
        path_sema[i] = malloc(sizeof(struct semaphore) * MAP_WIDTH);
        for (int j = 0; j < MAP_WIDTH; j++)
            sema_init(&path_sema[i][j], 1); // 1로 초기화: binary semaphore
    }

    // 3) 중앙 관제 노드 및 로봇 스레드 생성
    tid_t* threads = malloc(sizeof(tid_t) * (r_num + 1));

    struct cnt_args* args = malloc(sizeof(struct cnt_args));
    args->r_num = r_num;
    args->dest = dest;
    threads[0] = thread_create("CNT", 0, &run_cnt, args);

    for (int i = 1; i <= r_num; i++) {
        char name[4];
        snprintf(name, sizeof(name), "R%d", i);
        int* arg = malloc(sizeof(int));
        *arg = i - 1;
        threads[i] = thread_create(name, 0, &run_thread, arg);
    }
}
